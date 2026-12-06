//! The Teensy 4.1's built-in microSD slot on the uSDHC1 controller, 4-bit native
//! SD bus ("SDIO"), like the C++ SdFat library. The protocol (start-up, commands,
//! block transfers) is `autopilot::drivers::sdio`, tested on the PC with a fake
//! controller; this file only adds the pins, the register access and the
//! `embedded-sdmmc` block device on top.
//!
//! Clock: the BSP sets the USDHC1 root to 198 MHz (PLL2_PFD2 / 2); the driver
//! divides that to 386 kHz for start-up and 24.75 MHz for data.
//!
//! Build with `--features sd-spi` to get the old bit-banged SPI driver
//! (`sd_spi.rs`) instead, e.g. to compare speeds.

use core::cell::RefCell;
use core::fmt::Write as _;

use autopilot::drivers::sdio::{CardInfo, Reg, Registers, SdError, Sdio, SdioConfig};
use embedded_sdmmc::{Block, BlockCount, BlockDevice, BlockIdx};
use teensy4_bsp as bsp;

use bsp::hal::iomuxc;
use bsp::pins::t41::{P42, P43, P44, P45, P46, P47};
use bsp::ral;

use super::clock;
use super::sd::{CardStart, Diagnostic};

/// The slot: the controller and its six pads (Teensy pins 42-47).
pub struct SdPins {
    usdhc: ral::usdhc::USDHC1,
    _pads: (P45, P44, P43, P42, P47, P46),
}

impl SdPins {
    /// CMD = 45, CLK = 44, DAT0 = 43, DAT1 = 42, DAT2 = 47, DAT3 = 46.
    pub fn new(
        usdhc: ral::usdhc::USDHC1,
        mut cmd: P45,
        mut clk: P44,
        mut d0: P43,
        mut d1: P42,
        mut d2: P47,
        mut d3: P46,
    ) -> Self {
        // Same pads as SdFat: strongest drive, fast; 47k pull-ups on CMD and data
        // (the card's lines are open-drain-ish at start-up), keeper on CLK.
        let pad = |pull| {
            iomuxc::Config::zero()
                .set_speed(iomuxc::Speed::Fast)
                .set_drive_strength(iomuxc::DriveStrength::R0_7)
                .set_pull_keeper(Some(pull))
        };
        let pulled = iomuxc::PullKeeper::Pullup47k;
        iomuxc::usdhc::prepare(&mut cmd);
        iomuxc::configure(&mut cmd, pad(pulled));
        iomuxc::usdhc::prepare(&mut clk);
        iomuxc::configure(&mut clk, pad(iomuxc::PullKeeper::Keeper));
        iomuxc::usdhc::prepare(&mut d0);
        iomuxc::configure(&mut d0, pad(pulled));
        iomuxc::usdhc::prepare(&mut d1);
        iomuxc::configure(&mut d1, pad(pulled));
        iomuxc::usdhc::prepare(&mut d2);
        iomuxc::configure(&mut d2, pad(pulled));
        iomuxc::usdhc::prepare(&mut d3);
        iomuxc::configure(&mut d3, pad(pulled));
        Self { usdhc, _pads: (cmd, clk, d0, d1, d2, d3) }
    }
}

/// Register access for the driver (it owns USDHC1; no interrupt touches it).
pub struct Usdhc1(ral::usdhc::USDHC1);

impl Registers for Usdhc1 {
    fn read(&mut self, reg: Reg) -> u32 {
        let u = &self.0;
        match reg {
            Reg::BlkAtt => ral::read_reg!(ral::usdhc, u, BLK_ATT),
            Reg::CmdArg => ral::read_reg!(ral::usdhc, u, CMD_ARG),
            Reg::CmdXfrTyp => ral::read_reg!(ral::usdhc, u, CMD_XFR_TYP),
            Reg::CmdRsp0 => ral::read_reg!(ral::usdhc, u, CMD_RSP0),
            Reg::CmdRsp1 => ral::read_reg!(ral::usdhc, u, CMD_RSP1),
            Reg::CmdRsp2 => ral::read_reg!(ral::usdhc, u, CMD_RSP2),
            Reg::CmdRsp3 => ral::read_reg!(ral::usdhc, u, CMD_RSP3),
            Reg::DataPort => ral::read_reg!(ral::usdhc, u, DATA_BUFF_ACC_PORT),
            Reg::PresState => ral::read_reg!(ral::usdhc, u, PRES_STATE),
            Reg::ProtCtrl => ral::read_reg!(ral::usdhc, u, PROT_CTRL),
            Reg::SysCtrl => ral::read_reg!(ral::usdhc, u, SYS_CTRL),
            Reg::IntStatus => ral::read_reg!(ral::usdhc, u, INT_STATUS),
            Reg::IntStatusEn => ral::read_reg!(ral::usdhc, u, INT_STATUS_EN),
            Reg::IntSignalEn => ral::read_reg!(ral::usdhc, u, INT_SIGNAL_EN),
            Reg::WtmkLvl => ral::read_reg!(ral::usdhc, u, WTMK_LVL),
            Reg::MixCtrl => ral::read_reg!(ral::usdhc, u, MIX_CTRL),
        }
    }

    fn write(&mut self, reg: Reg, value: u32) {
        let u = &self.0;
        match reg {
            Reg::BlkAtt => ral::write_reg!(ral::usdhc, u, BLK_ATT, value),
            Reg::CmdArg => ral::write_reg!(ral::usdhc, u, CMD_ARG, value),
            Reg::CmdXfrTyp => ral::write_reg!(ral::usdhc, u, CMD_XFR_TYP, value),
            Reg::DataPort => ral::write_reg!(ral::usdhc, u, DATA_BUFF_ACC_PORT, value),
            Reg::ProtCtrl => ral::write_reg!(ral::usdhc, u, PROT_CTRL, value),
            Reg::SysCtrl => ral::write_reg!(ral::usdhc, u, SYS_CTRL, value),
            Reg::IntStatus => ral::write_reg!(ral::usdhc, u, INT_STATUS, value),
            Reg::IntStatusEn => ral::write_reg!(ral::usdhc, u, INT_STATUS_EN, value),
            Reg::IntSignalEn => ral::write_reg!(ral::usdhc, u, INT_SIGNAL_EN, value),
            Reg::WtmkLvl => ral::write_reg!(ral::usdhc, u, WTMK_LVL, value),
            Reg::MixCtrl => ral::write_reg!(ral::usdhc, u, MIX_CTRL, value),
            // read-only registers
            Reg::CmdRsp0 | Reg::CmdRsp1 | Reg::CmdRsp2 | Reg::CmdRsp3 | Reg::PresState => {}
        }
    }

    fn now_us(&mut self) -> u32 {
        clock::now_us() as u32
    }
}

/// The card as an `embedded-sdmmc` block device. `embedded-sdmmc` asks for
/// `&self`, hence the `RefCell` (only the logger's task ever uses it).
pub struct SdioCard {
    sd: RefCell<Sdio<Usdhc1>>,
    _pads: (P45, P44, P43, P42, P47, P46),
}

impl SdioCard {
    pub fn info(&self) -> Option<CardInfo> {
        self.sd.borrow().info()
    }

    /// Reads `count` blocks from `start` in one multi-block command, `per`
    /// blocks at a time, and returns kB/s. Only reads: nothing on the card changes.
    pub fn raw_read_kbps(&self, start: u32, count: u32) -> Result<f32, SdError> {
        const PER: usize = 16;
        let mut buf = [[0u8; 512]; PER];
        let mut sd = self.sd.borrow_mut();
        let began = clock::now_us();
        let mut done = 0;
        while done < count {
            let n = (count - done).min(PER as u32) as usize;
            sd.read_blocks(start + done, buf[..n].iter_mut())?;
            done += n as u32;
        }
        let us = (clock::now_us() - began).max(1) as f32;
        Ok(count as f32 * 512.0 / (us / 1000.0)) // bytes per ms = kB/s
    }
}

impl CardStart for SdioCard {
    fn from_pins(pins: SdPins) -> Self {
        let SdPins { usdhc, _pads } = pins;
        let config = SdioConfig { base_clock_hz: bsp::board::USDHC1_FREQUENCY, ..SdioConfig::default() };
        Self { sd: RefCell::new(Sdio::new(Usdhc1(usdhc), config)), _pads }
    }

    fn start(&mut self, diag: &mut Diagnostic) -> bool {
        match self.sd.get_mut().init() {
            Ok(i) => {
                let _ = write!(
                    diag,
                    "card_mb={} type={} bus=sdio4 clock_khz={} ",
                    (i.blocks as u64 * 512 / 1_000_000) as u32,
                    i.kind(),
                    i.clock_khz
                );
                true
            }
            Err(e) => {
                // The error text already says what to check (e.g. card not seated).
                let _ = write!(diag, "card_init:{} bus=sdio4", e);
                false
            }
        }
    }

    fn bus(&self) -> &'static str {
        "sdio4"
    }
}

impl BlockDevice for SdioCard {
    type Error = SdError;

    fn read(&self, blocks: &mut [Block], start: BlockIdx) -> Result<(), SdError> {
        self.sd
            .borrow_mut()
            .read_blocks(start.0, blocks.iter_mut().map(|b| &mut b.contents))
    }

    fn write(&self, blocks: &[Block], start: BlockIdx) -> Result<(), SdError> {
        self.sd
            .borrow_mut()
            .write_blocks(start.0, blocks.iter().map(|b| &b.contents))
    }

    fn num_blocks(&self) -> Result<BlockCount, SdError> {
        Ok(BlockCount(self.sd.borrow().info().ok_or(SdError::NotInitialized)?.blocks))
    }
}
