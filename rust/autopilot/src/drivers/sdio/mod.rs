//! microSD over the i.MX RT1062's uSDHC controller: the card's native 4-bit bus
//! ("SDIO"), the way the Teensy's C++ SdFat library drives the built-in slot.
//!
//! This file is the protocol only: card start-up, commands, block reads and
//! writes. The firmware supplies register access ([`Registers`], on the real
//! USDHC1 in `firmware/src/platform/sdio.rs`); the tests supply a fake controller
//! with a fake card, so everything here also runs on the PC.
//!
//! Start-up (SD Physical Layer Simplified Spec, section 4.2), same order as SdFat:
//!
//! ```text
//! 80 clocks -> CMD0 idle -> CMD8 voltage check (no answer = old v1 card)
//! -> ACMD41 until ready (answer bit 30: high capacity = block addresses,
//!    otherwise byte addresses, like the 512 MB card from the Pocket)
//! -> CMD2 card id -> CMD3 card address -> CMD9 size (CSD) -> CMD7 select
//! -> ACMD6 4-bit bus -> CMD16 512-byte blocks -> 25 MHz clock
//! ```
//!
//! Data moves by programmed I/O through the controller's FIFO in 16-word bursts
//! (no DMA, so no cache maintenance). One block: CMD17 / CMD24. Several: CMD18 /
//! CMD25 with the controller sending CMD12 by itself at the end. Every wait has a
//! deadline; after a failed transfer the controller's command and data lines are
//! reset so the next call starts clean.

use core::fmt;

/// The uSDHC registers this driver uses (i.MX RT1060 reference manual, chapter 28).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reg {
    BlkAtt,
    CmdArg,
    CmdXfrTyp,
    CmdRsp0,
    CmdRsp1,
    CmdRsp2,
    CmdRsp3,
    DataPort,
    PresState,
    ProtCtrl,
    SysCtrl,
    IntStatus,
    IntStatusEn,
    IntSignalEn,
    WtmkLvl,
    MixCtrl,
}

/// Register access plus a clock, supplied by the firmware (or a test fake).
pub trait Registers {
    fn read(&mut self, reg: Reg) -> u32;
    fn write(&mut self, reg: Reg, value: u32);
    /// Free-running microseconds; wrapping is fine.
    fn now_us(&mut self) -> u32;
}

// PRES_STATE
const CIHB: u32 = 1 << 0; // command line busy
const CDIHB: u32 = 1 << 1; // data line busy
const SDSTB: u32 = 1 << 3; // SD clock stable
const BWEN: u32 = 1 << 10; // FIFO has room for a write burst
const BREN: u32 = 1 << 11; // FIFO has a read burst ready
const DAT0: u32 = 1 << 24; // DAT0 level: low = card busy programming
// SYS_CTRL
const DVS_MASK: u32 = 0xF << 4;
const SDCLKFS_MASK: u32 = 0xFF << 8;
const DTOCV_MASK: u32 = 0xF << 16;
const RSTA: u32 = 1 << 24;
const RSTC: u32 = 1 << 25;
const RSTD: u32 = 1 << 26;
const INITA: u32 = 1 << 27;
// INT_STATUS
const CC: u32 = 1 << 0;
const TC: u32 = 1 << 1;
const CTOE: u32 = 1 << 16;
const CMD_ERRORS: u32 = 0xF << 16; // timeout, CRC, end bit, index
const DATA_ERRORS: u32 = (0x7 << 20) | (1 << 24) | (1 << 28); // timeout, CRC, end bit, auto CMD12, DMA
// PROT_CTRL
const DTW_MASK: u32 = 0x3 << 1;
const DTW_4BIT: u32 = 0x1 << 1;
const EMODE_MASK: u32 = 0x3 << 4;
const EMODE_LITTLE: u32 = 0x2 << 4;
// MIX_CTRL (low byte only; the rest is tuning/DDR, left alone)
const BCEN: u32 = 1 << 1;
const AC12EN: u32 = 1 << 2;
const DTDSEL: u32 = 1 << 4; // read
const MSBSEL: u32 = 1 << 5;
// CMD_XFR_TYP
const DPSEL: u32 = 1 << 21;
const CICEN: u32 = 1 << 20;
const CCCEN: u32 = 1 << 19;

/// Words per FIFO burst (the watermark): 16 words = 64 bytes, 8 bursts per block.
const WML: usize = 16;
/// R1 card status bits that mean the command failed (out of range, address,
/// block length, erase, write protect, CRC, illegal command, ECC, controller,
/// general error, CSD overwrite, write-protect erase skip, auth sequence).
pub const R1_ERRORS: u32 = 0xFDF9_8008;

/// Timeouts and clocks. The defaults match SdFat on the Teensy 4.1.
#[derive(Clone, Copy, Debug)]
pub struct SdioConfig {
    /// USDHC1 root clock: the Teensy BSP sets PLL2_PFD2 (396 MHz) / 2.
    pub base_clock_hz: u32,
    /// Start-up clock (the spec allows 100-400 kHz).
    pub init_khz: u32,
    /// Data clock after start-up (default speed mode is up to 25 MHz).
    pub data_khz: u32,
    pub command_timeout_us: u32,
    pub data_timeout_us: u32,
    /// How long a card may stay busy (DAT0 low) after a write.
    pub busy_timeout_us: u32,
    /// How long ACMD41 may say "still powering up".
    pub power_up_timeout_us: u32,
}
impl Default for SdioConfig {
    fn default() -> Self {
        Self {
            base_clock_hz: 198_000_000,
            init_khz: 400,
            data_khz: 25_000,
            command_timeout_us: 100_000,
            data_timeout_us: 250_000,
            busy_timeout_us: 500_000,
            power_up_timeout_us: 1_000_000,
        }
    }
}

/// What went wrong, specific enough to say what to check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SdError {
    /// No answer to a command: card missing, not pushed in, or stuck in SPI mode.
    NoResponse(u8),
    /// The answer to a command was corrupted (CRC / end bit / index): status bits.
    BadResponse(u8, u32),
    /// The card's R1 status reports an error for this command.
    CardStatus(u8, u32),
    /// The card answered something this driver doesn't handle.
    Unsupported(&'static str),
    /// ACMD41 kept saying "busy" (card never finished powering up).
    PowerUpTimeout,
    /// The controller never got to a state (which one).
    ControllerTimeout(&'static str),
    /// Data phase error (timeout / CRC / end bit / auto CMD12): status bits.
    Data(u32),
    /// The FIFO stopped moving during a transfer.
    DataTimeout,
    /// The card stayed busy after a write.
    BusyTimeout,
    NotInitialized,
    OutOfRange,
}
impl fmt::Display for SdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            SdError::NoResponse(c) => write!(
                f,
                "no answer to CMD{c} (no card, not pushed in fully, or still in SPI mode from the old SPI \
                 driver: unplug USB and the bench supply for 5 s)"
            ),
            SdError::BadResponse(c, s) => write!(f, "corrupted answer to CMD{c} (status 0x{s:08X})"),
            SdError::CardStatus(c, s) => write!(f, "card reports an error for CMD{c} (R1 0x{s:08X})"),
            SdError::Unsupported(why) => write!(f, "unsupported card: {why}"),
            SdError::PowerUpTimeout => write!(f, "card never finished powering up (ACMD41 busy for 1 s)"),
            SdError::ControllerTimeout(what) => write!(f, "SD controller stuck waiting for {what}"),
            SdError::Data(s) => write!(f, "data transfer error (status 0x{s:08X})"),
            SdError::DataTimeout => write!(f, "data transfer stalled"),
            SdError::BusyTimeout => write!(f, "card stayed busy after a write"),
            SdError::NotInitialized => write!(f, "card not started"),
            SdError::OutOfRange => write!(f, "block number past the end of the card"),
        }
    }
}
impl core::error::Error for SdError {}

/// What start-up found out about the card.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CardInfo {
    /// 512-byte blocks.
    pub blocks: u32,
    /// SDHC/SDXC (block addresses) vs SDSC (byte addresses).
    pub high_capacity: bool,
    /// Answered CMD8 (physical layer 2.00 or later).
    pub version2: bool,
    /// Relative card address, already shifted into the argument's top half.
    pub rca: u32,
    /// The data clock actually reached.
    pub clock_khz: u32,
    pub cid: [u32; 4],
    pub csd: [u32; 4],
}
impl CardInfo {
    pub fn kind(&self) -> &'static str {
        match (self.version2, self.high_capacity) {
            (false, _) => "SDSC v1",
            (true, false) => "SDSC v2 (<=2 GB)",
            (true, true) => "SDHC/SDXC",
        }
    }
    pub fn megabytes(&self) -> u32 {
        self.blocks / 2048
    }
}

/// Response kinds (SD spec 4.9).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Resp {
    None,
    R1,
    R1b,
    R2,
    R3,
    R6,
    R7,
}

/// The CMD_XFR_TYP value for a command (response length and which checks the
/// controller does on the answer; R2 has no index, R3 has neither CRC nor index).
fn xfr_typ(index: u8, resp: Resp, data: bool) -> u32 {
    let (rsptyp, checks) = match resp {
        Resp::None => (0, 0),
        Resp::R2 => (1, CCCEN),
        Resp::R3 => (2, 0),
        Resp::R1 | Resp::R6 | Resp::R7 => (2, CICEN | CCCEN),
        Resp::R1b => (3, CICEN | CCCEN),
    };
    ((index as u32 & 0x3F) << 24) | if data { DPSEL } else { 0 } | checks | (rsptyp << 16)
}

/// SYS_CTRL prescaler and divisor fields for the fastest clock not above
/// `max_khz`, and the clock that gives (kHz). Same search as SdFat's `setSdclk`.
pub fn clock_dividers(base_hz: u32, max_khz: u32) -> (u32, u32, u32) {
    let max_hz = max_khz.saturating_mul(1000).max(1);
    let mut prescale = 1u32;
    while base_hz / (prescale * 16) > max_hz && prescale < 256 {
        prescale <<= 1;
    }
    let mut divisor = 1u32;
    while base_hz / (prescale * divisor) > max_hz && divisor < 16 {
        divisor += 1;
    }
    (prescale >> 1, divisor - 1, base_hz / (1000 * prescale * divisor))
}

/// Bits `hi..=lo` of a CSD/CID register. The controller keeps response bits
/// 127..8 (it drops the CRC byte): RSP0 = bits 39..8, RSP1 = 71..40,
/// RSP2 = 103..72, RSP3 = 127..104.
pub fn reg_bits(words: [u32; 4], hi: u32, lo: u32) -> u32 {
    let mut value = 0u32;
    for bit in (lo..=hi).rev() {
        let k = bit - 8;
        value = (value << 1) | ((words[(k / 32) as usize] >> (k % 32)) & 1);
    }
    value
}

/// Card size in 512-byte blocks from its CSD (version 1.0 or 2.0 layout).
pub fn csd_blocks(csd: [u32; 4]) -> Result<u32, SdError> {
    match reg_bits(csd, 127, 126) {
        0 => {
            let c_size = reg_bits(csd, 73, 62);
            let mult = reg_bits(csd, 49, 47);
            let read_bl_len = reg_bits(csd, 83, 80);
            if !(9..=11).contains(&read_bl_len) {
                return Err(SdError::Unsupported("CSD v1 block length outside 512..2048"));
            }
            let blocks = (c_size + 1) << (mult + 2 + read_bl_len - 9);
            Ok(blocks)
        }
        1 => Ok((reg_bits(csd, 69, 48) + 1) * 1024),
        _ => Err(SdError::Unsupported("CSD version 3 (SDUC, over 2 TB)")),
    }
}

/// The card driver. Not started until [`Sdio::init`] succeeds.
pub struct Sdio<R: Registers> {
    regs: R,
    pub config: SdioConfig,
    info: Option<CardInfo>,
}

impl<R: Registers> Sdio<R> {
    pub fn new(regs: R, config: SdioConfig) -> Self {
        Self { regs, config, info: None }
    }

    pub fn info(&self) -> Option<CardInfo> {
        self.info
    }

    pub fn registers(&mut self) -> &mut R {
        &mut self.regs
    }

    /// Forget the card (it was removed, or a transfer failed badly).
    pub fn mark_uninitialized(&mut self) {
        self.info = None;
    }

    // ------------------------------------------------------------ waiting
    fn wait_until(&mut self, timeout_us: u32, mut done: impl FnMut(&mut R) -> bool) -> bool {
        let start = self.regs.now_us();
        loop {
            if done(&mut self.regs) {
                return true;
            }
            if self.regs.now_us().wrapping_sub(start) > timeout_us {
                return done(&mut self.regs);
            }
        }
    }

    fn wait_clear(&mut self, reg: Reg, mask: u32, timeout_us: u32, what: &'static str) -> Result<(), SdError> {
        if self.wait_until(timeout_us, |r| r.read(reg) & mask == 0) {
            Ok(())
        } else {
            Err(SdError::ControllerTimeout(what))
        }
    }

    fn set_bits(&mut self, reg: Reg, bits: u32) {
        let v = self.regs.read(reg);
        self.regs.write(reg, v | bits);
    }

    fn reset_lines(&mut self, bits: u32) {
        self.set_bits(Reg::SysCtrl, bits);
        let _ = self.wait_clear(Reg::SysCtrl, bits, 10_000, "line reset");
    }

    fn wait_not_busy(&mut self) -> Result<(), SdError> {
        let timeout = self.config.busy_timeout_us;
        if self.wait_until(timeout, |r| r.read(Reg::PresState) & DAT0 != 0) {
            Ok(())
        } else {
            Err(SdError::BusyTimeout)
        }
    }

    // ------------------------------------------------------------ commands
    fn command(&mut self, index: u8, arg: u32, resp: Resp, data: bool) -> Result<u32, SdError> {
        let inhibit = if data || resp == Resp::R1b { CIHB | CDIHB } else { CIHB };
        let timeout = self.config.command_timeout_us;
        self.wait_clear(Reg::PresState, inhibit, timeout, "command line")?;
        self.regs.write(Reg::IntStatus, CC | TC | CMD_ERRORS | DATA_ERRORS);
        self.regs.write(Reg::CmdArg, arg);
        self.regs.write(Reg::CmdXfrTyp, xfr_typ(index, resp, data));
        let mut status = 0;
        let finished = self.wait_until(timeout, |r| {
            status = r.read(Reg::IntStatus);
            status & (CC | CMD_ERRORS) != 0
        });
        if status & CMD_ERRORS != 0 {
            self.regs.write(Reg::IntStatus, CMD_ERRORS | CC);
            self.reset_lines(RSTC);
            return Err(if status & CTOE != 0 {
                SdError::NoResponse(index)
            } else {
                SdError::BadResponse(index, status)
            });
        }
        if !finished {
            self.reset_lines(RSTC);
            return Err(SdError::ControllerTimeout("command complete"));
        }
        self.regs.write(Reg::IntStatus, CC);
        let r0 = self.regs.read(Reg::CmdRsp0);
        if resp == Resp::R1b && !data {
            self.wait_not_busy()?;
            self.regs.write(Reg::IntStatus, TC);
        }
        Ok(r0)
    }

    /// An application command (CMD55 first).
    fn app_command(&mut self, index: u8, arg: u32, resp: Resp) -> Result<u32, SdError> {
        let rca = self.info.map(|i| i.rca).unwrap_or(0);
        self.command(55, rca, Resp::R1, false)?;
        self.command(index, arg, resp, false)
    }

    fn response128(&mut self) -> [u32; 4] {
        [
            self.regs.read(Reg::CmdRsp0),
            self.regs.read(Reg::CmdRsp1),
            self.regs.read(Reg::CmdRsp2),
            self.regs.read(Reg::CmdRsp3),
        ]
    }

    fn set_clock(&mut self, khz: u32) -> Result<u32, SdError> {
        let (prescale, divisor, actual) = clock_dividers(self.config.base_clock_hz, khz);
        let sys = self.regs.read(Reg::SysCtrl) & !(DTOCV_MASK | DVS_MASK | SDCLKFS_MASK);
        self.regs.write(Reg::SysCtrl, sys | (0xE << 16) | (prescale << 8) | (divisor << 4));
        if !self.wait_until(100_000, |r| r.read(Reg::PresState) & SDSTB != 0) {
            return Err(SdError::ControllerTimeout("SD clock to settle"));
        }
        Ok(actual)
    }

    // ------------------------------------------------------------ start-up
    /// Reset the controller and start the card. Safe to call again at any time.
    pub fn init(&mut self) -> Result<CardInfo, SdError> {
        self.info = None;
        self.set_bits(Reg::SysCtrl, RSTA);
        self.wait_clear(Reg::SysCtrl, RSTA, 100_000, "controller reset")?;
        // SdFat does this on the RT1062 after a reset (bit 31 is "reserved, set").
        self.set_bits(Reg::MixCtrl, 1 << 31);
        self.set_clock(self.config.init_khz)?;
        let prot = self.regs.read(Reg::ProtCtrl) & !(DTW_MASK | EMODE_MASK);
        self.regs.write(Reg::ProtCtrl, prot | EMODE_LITTLE); // 1-bit bus until ACMD6
        self.regs.write(Reg::IntStatusEn, u32::MAX); // latch every status flag (we poll)
        self.regs.write(Reg::IntSignalEn, 0); // no interrupts
        self.regs.write(Reg::WtmkLvl, (WML as u32) | ((WML as u32) << 16));
        self.regs.write(Reg::IntStatus, u32::MAX);
        self.set_bits(Reg::SysCtrl, INITA);
        self.wait_clear(Reg::SysCtrl, INITA, 100_000, "80 start-up clocks")?;

        self.command(0, 0, Resp::None, false)?;
        let version2 = match self.command(8, 0x1AA, Resp::R7, false) {
            Ok(echo) if echo & 0xFFF == 0x1AA => true,
            Ok(_) => return Err(SdError::Unsupported("CMD8 voltage check failed")),
            Err(SdError::NoResponse(_)) => false, // physical layer 1.x card
            Err(e) => return Err(e),
        };
        // 3.2-3.4 V, plus "I handle high capacity" on v2 cards.
        let arg = if version2 { 0x4030_0000 } else { 0x0030_0000 };
        let start = self.regs.now_us();
        let ocr = loop {
            let ocr = self.app_command(41, arg, Resp::R3)?;
            if ocr & (1 << 31) != 0 {
                break ocr;
            }
            if self.regs.now_us().wrapping_sub(start) > self.config.power_up_timeout_us {
                return Err(SdError::PowerUpTimeout);
            }
        };
        let high_capacity = version2 && ocr & (1 << 30) != 0;

        self.command(2, 0, Resp::R2, false)?;
        let cid = self.response128();
        let mut rca = 0;
        for _ in 0..3 {
            rca = self.command(3, 0, Resp::R6, false)? & 0xFFFF_0000;
            if rca != 0 {
                break; // 0 is reserved; the spec says ask again
            }
        }
        if rca == 0 {
            return Err(SdError::Unsupported("card kept publishing address 0"));
        }
        self.command(9, rca, Resp::R2, false)?;
        let csd = self.response128();
        let blocks = csd_blocks(csd)?;
        self.command(7, rca, Resp::R1b, false)?;

        let mut info = CardInfo { blocks, high_capacity, version2, rca, clock_khz: 0, cid, csd };
        self.info = Some(info); // app commands need the address
        let started = (|| {
            self.app_command(6, 2, Resp::R1)?; // card: 4-bit bus
            let prot = self.regs.read(Reg::ProtCtrl) & !DTW_MASK;
            self.regs.write(Reg::ProtCtrl, prot | DTW_4BIT); // controller: 4-bit bus
            self.command(16, 512, Resp::R1, false)?; // SDSC cards: 512-byte blocks
            self.set_clock(self.config.data_khz)
        })();
        match started {
            Ok(khz) => {
                info.clock_khz = khz;
                self.info = Some(info);
                Ok(info)
            }
            Err(e) => {
                self.info = None;
                Err(e)
            }
        }
    }

    /// The card's R1 status (CMD13); bits 12..9 are its state (4 = transfer).
    pub fn card_status(&mut self) -> Result<u32, SdError> {
        let rca = self.info.ok_or(SdError::NotInitialized)?.rca;
        self.command(13, rca, Resp::R1, false)
    }

    // ------------------------------------------------------------ data
    fn check_range(&self, start: u32, count: usize) -> Result<CardInfo, SdError> {
        let info = self.info.ok_or(SdError::NotInitialized)?;
        let end = start.checked_add(count as u32).ok_or(SdError::OutOfRange)?;
        if count > 0xFFFF || end > info.blocks {
            return Err(SdError::OutOfRange);
        }
        Ok(info)
    }

    fn start_transfer(&mut self, info: CardInfo, start: u32, count: u32, read: bool) -> Result<(), SdError> {
        self.wait_not_busy()?; // a previous write may still be programming
        self.regs.write(Reg::BlkAtt, (count << 16) | 512);
        let multi = if count > 1 { MSBSEL | BCEN | AC12EN } else { 0 };
        let mix = self.regs.read(Reg::MixCtrl) & !0xFF;
        self.regs.write(Reg::MixCtrl, mix | multi | if read { DTDSEL } else { 0 });
        let address = if info.high_capacity { start } else { start * 512 };
        let index = match (read, count > 1) {
            (true, false) => 17,
            (true, true) => 18,
            (false, false) => 24,
            (false, true) => 25,
        };
        let status = self.command(index, address, Resp::R1, true)?;
        if status & R1_ERRORS != 0 {
            return Err(SdError::CardStatus(index, status));
        }
        Ok(())
    }

    /// Waits for room (write) or data (read) in the FIFO, watching for data errors.
    fn wait_fifo(&mut self, ready: u32) -> Result<(), SdError> {
        let timeout = self.config.data_timeout_us;
        let mut status = 0;
        let ok = self.wait_until(timeout, |r| {
            status = r.read(Reg::IntStatus) & DATA_ERRORS;
            status != 0 || r.read(Reg::PresState) & ready != 0
        });
        if status != 0 {
            Err(SdError::Data(status))
        } else if ok {
            Ok(())
        } else {
            Err(SdError::DataTimeout)
        }
    }

    fn finish_transfer(&mut self) -> Result<(), SdError> {
        let timeout = self.config.data_timeout_us;
        let mut status = 0;
        let ok = self.wait_until(timeout, |r| {
            status = r.read(Reg::IntStatus);
            status & (TC | DATA_ERRORS) != 0
        });
        self.regs.write(Reg::IntStatus, TC | DATA_ERRORS | CC);
        if status & DATA_ERRORS != 0 {
            Err(SdError::Data(status & DATA_ERRORS))
        } else if ok {
            Ok(())
        } else {
            Err(SdError::DataTimeout)
        }
    }

    /// After a failed transfer: stop the card (CMD12), reset both lines.
    fn recover(&mut self) {
        self.reset_lines(RSTC | RSTD);
        let _ = self.command(12, 0, Resp::R1b, false);
        self.reset_lines(RSTC | RSTD);
        self.regs.write(Reg::IntStatus, u32::MAX);
    }

    /// Reads consecutive blocks starting at `start` (one command for all of them).
    pub fn read_blocks<'a, I>(&mut self, start: u32, blocks: I) -> Result<(), SdError>
    where
        I: ExactSizeIterator<Item = &'a mut [u8; 512]>,
    {
        let count = blocks.len();
        if count == 0 {
            return Ok(());
        }
        let info = self.check_range(start, count)?;
        let result = (|| {
            self.start_transfer(info, start, count as u32, true)?;
            for block in blocks {
                for burst in block.chunks_exact_mut(4 * WML) {
                    self.wait_fifo(BREN)?;
                    for word in burst.chunks_exact_mut(4) {
                        word.copy_from_slice(&self.regs.read(Reg::DataPort).to_le_bytes());
                    }
                }
            }
            self.finish_transfer()
        })();
        if result.is_err() {
            self.recover();
        }
        result
    }

    /// Writes consecutive blocks starting at `start`, and waits until the card
    /// has finished programming them.
    pub fn write_blocks<'a, I>(&mut self, start: u32, blocks: I) -> Result<(), SdError>
    where
        I: ExactSizeIterator<Item = &'a [u8; 512]>,
    {
        let count = blocks.len();
        if count == 0 {
            return Ok(());
        }
        let info = self.check_range(start, count)?;
        let result = (|| {
            self.start_transfer(info, start, count as u32, false)?;
            for block in blocks {
                for burst in block.chunks_exact(4 * WML) {
                    self.wait_fifo(BWEN)?;
                    for word in burst.chunks_exact(4) {
                        self.regs.write(Reg::DataPort, u32::from_le_bytes([word[0], word[1], word[2], word[3]]));
                    }
                }
            }
            self.finish_transfer()?;
            self.wait_not_busy()
        })();
        if result.is_err() {
            self.recover();
        }
        result
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
