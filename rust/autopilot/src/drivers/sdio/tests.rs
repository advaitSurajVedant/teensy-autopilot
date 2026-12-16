//! Tests for the SDIO (uSDHC) SD card driver, against a fake controller with a
//! fake card behind it. PC: `python tools/test.py sdio`. The real card is tested
//! by the SD bench run (`tools/run/sd_logger_test.bat`).
use super::*;
use crate::testkit::prelude::*;

crate::cases!("drivers/sdio":
    clock_dividers_match_sdfat,
    csd_sizes_v1_and_v2,
    starts_the_512mb_pocket_card,
    starts_an_sdhc_card_with_block_addresses,
    starts_an_old_v1_card_without_cmd8,
    reports_a_missing_card,
    writes_and_reads_back_one_and_many_blocks,
    waits_while_the_card_is_busy,
    data_error_resets_and_next_transfer_works,
    refuses_out_of_range_and_unstarted,
);

// ------------------------------------------------------------------ fake card
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    Missing,
    /// Physical layer 1.x: no answer to CMD8, byte addresses.
    V1,
    /// v2, standard capacity (<= 2 GB): byte addresses. The Pocket's 512 MB card.
    V2Sdsc,
    /// v2, high capacity: block addresses.
    Sdhc,
}

const STORE: usize = 8; // blocks kept in memory (block numbers are taken modulo this)

/// A uSDHC with a card behind it. Every register access advances time by 1 µs.
pub struct FakeUsdhc {
    pub kind: Kind,
    pub csd: [u32; 4],
    pub blocks: u32,
    pub power_up_polls: u32,
    pub store: [[u8; 512]; STORE],
    pub log: heapless::Vec<(u8, u32), 96>,
    pub bus_4bit_requested: bool,
    pub busy_reads: u32,
    pub busy_after_write: u32,
    /// Set this data error (INT_STATUS bits) on the next data command.
    pub fail_next_data: u32,
    now: u32,
    sys: u32,
    prot: u32,
    status: u32,
    mix: u32,
    blk_att: u32,
    arg: u32,
    rsp: [u32; 4],
    app: bool,
    // current data transfer
    reading: bool,
    writing: bool,
    cur_block: u32,
    left_blocks: u32,
    word: usize,
}

/// CSD with `fields` ((hi, lo, value), ...) set; the rest zero.
pub fn make_csd(fields: &[(u32, u32, u32)]) -> [u32; 4] {
    let mut w = [0u32; 4];
    for &(hi, lo, value) in fields {
        for bit in lo..=hi {
            let k = bit - 8;
            if value >> (bit - lo) & 1 != 0 {
                w[(k / 32) as usize] |= 1 << (k % 32);
            }
        }
    }
    w
}

impl FakeUsdhc {
    pub fn new(kind: Kind) -> Self {
        // 512 MB SDSC: C_SIZE 1919, C_SIZE_MULT 7, READ_BL_LEN 9 -> 983040 blocks
        let (csd, blocks) = match kind {
            Kind::Sdhc => (make_csd(&[(127, 126, 1), (69, 48, 15159)]), 15160 * 1024),
            _ => (make_csd(&[(127, 126, 0), (73, 62, 1919), (49, 47, 7), (83, 80, 9)]), 983_040),
        };
        Self {
            kind,
            csd,
            blocks,
            power_up_polls: 3,
            store: [[0; 512]; STORE],
            log: heapless::Vec::new(),
            bus_4bit_requested: false,
            busy_reads: 0,
            busy_after_write: 0,
            fail_next_data: 0,
            now: 0,
            sys: 0x0080_800F,
            prot: 0x0880_0020,
            status: 0,
            mix: 0x8000_0000,
            blk_att: 0,
            arg: 0,
            rsp: [0; 4],
            app: false,
            reading: false,
            writing: false,
            cur_block: 0,
            left_blocks: 0,
            word: 0,
        }
    }

    pub fn commands(&self) -> heapless::Vec<u8, 96> {
        self.log.iter().map(|c| c.0).collect()
    }

    pub fn arg_of(&self, cmd: u8) -> Option<u32> {
        self.log.iter().rev().find(|c| c.0 == cmd).map(|c| c.1)
    }

    fn block_of(&self, address: u32) -> u32 {
        if self.kind == Kind::Sdhc {
            address
        } else {
            address / 512
        }
    }

    fn command(&mut self, index: u8) {
        let _ = self.log.push((index, self.arg));
        let app = core::mem::replace(&mut self.app, false);
        if index == 0 {
            self.status |= CC; // no response expected, so nothing can time out
            return;
        }
        if self.kind == Kind::Missing || (index == 8 && self.kind == Kind::V1) {
            self.status |= CTOE;
            return;
        }
        self.rsp = [0x900, 0, 0, 0]; // R1: transfer state, no errors
        match (index, app) {
            (8, _) => self.rsp[0] = self.arg & 0xFFF,
            (55, _) => {
                self.app = true;
                self.rsp[0] = 0x120;
            }
            (41, true) => {
                if self.power_up_polls > 0 {
                    self.power_up_polls -= 1;
                    self.rsp[0] = 0x00FF_8000;
                } else {
                    let ccs = self.kind == Kind::Sdhc && self.arg & (1 << 30) != 0;
                    self.rsp[0] = 0x80FF_8000 | if ccs { 1 << 30 } else { 0 };
                }
            }
            (2, _) => self.rsp = [0x1111_1111, 0x2222_2222, 0x3333_3333, 0x0044_4444],
            (3, _) => self.rsp[0] = 0xB368_0500,
            (9, _) => self.rsp = self.csd,
            (6, true) => self.bus_4bit_requested = self.arg == 2,
            (17 | 18 | 24 | 25, _) => {
                let count = if index == 17 || index == 24 { 1 } else { self.blk_att >> 16 };
                let misaligned = self.kind != Kind::Sdhc && self.arg % 512 != 0;
                if misaligned {
                    self.rsp[0] = 1 << 30; // ADDRESS_ERROR
                }
                self.cur_block = self.block_of(self.arg);
                self.left_blocks = count;
                self.word = 0;
                self.reading = index == 17 || index == 18;
                self.writing = !self.reading;
                if self.fail_next_data != 0 {
                    self.status |= core::mem::take(&mut self.fail_next_data);
                    self.reading = false;
                    self.writing = false;
                }
            }
            _ => {}
        }
        self.status |= CC;
    }

    fn advance_word(&mut self) {
        self.word += 1;
        if self.word == 128 {
            self.word = 0;
            self.cur_block += 1;
            self.left_blocks -= 1;
            if self.left_blocks == 0 {
                if self.writing {
                    self.busy_reads = self.busy_after_write;
                }
                self.reading = false;
                self.writing = false;
                self.status |= TC;
            }
        }
    }
}

impl Registers for FakeUsdhc {
    fn read(&mut self, reg: Reg) -> u32 {
        self.now += 1;
        match reg {
            Reg::SysCtrl => self.sys,
            Reg::ProtCtrl => self.prot,
            Reg::IntStatus => self.status,
            Reg::MixCtrl => self.mix,
            Reg::BlkAtt => self.blk_att,
            Reg::CmdRsp0 => self.rsp[0],
            Reg::CmdRsp1 => self.rsp[1],
            Reg::CmdRsp2 => self.rsp[2],
            Reg::CmdRsp3 => self.rsp[3],
            Reg::PresState => {
                let mut p = SDSTB;
                if self.busy_reads > 0 {
                    self.busy_reads -= 1;
                } else {
                    p |= DAT0;
                }
                if self.reading {
                    p |= BREN;
                }
                if self.writing {
                    p |= BWEN;
                }
                p
            }
            Reg::DataPort => {
                if !self.reading {
                    return 0xDEAD_BEEF;
                }
                let b = &self.store[self.cur_block as usize % STORE];
                let i = self.word * 4;
                let v = u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
                self.advance_word();
                v
            }
            _ => 0,
        }
    }

    fn write(&mut self, reg: Reg, value: u32) {
        self.now += 1;
        match reg {
            // resets and the 80 start-up clocks finish instantly
            Reg::SysCtrl => {
                if value & RSTD != 0 {
                    self.reading = false; // a data line reset abandons the transfer
                    self.writing = false;
                }
                self.sys = value & !(RSTA | RSTC | RSTD | INITA)
            }
            Reg::ProtCtrl => self.prot = value,
            Reg::IntStatus => self.status &= !value,
            Reg::MixCtrl => self.mix = value,
            Reg::BlkAtt => self.blk_att = value,
            Reg::CmdArg => self.arg = value,
            Reg::CmdXfrTyp => self.command((value >> 24) as u8 & 0x3F),
            Reg::DataPort => {
                if self.writing {
                    let i = self.word * 4;
                    let block = self.cur_block as usize % STORE;
                    self.store[block][i..i + 4].copy_from_slice(&value.to_le_bytes());
                    self.advance_word();
                }
            }
            _ => {}
        }
    }

    fn now_us(&mut self) -> u32 {
        self.now
    }
}

fn started(kind: Kind) -> Result<Sdio<FakeUsdhc>, Fail> {
    let mut sd = Sdio::new(FakeUsdhc::new(kind), SdioConfig::default());
    match sd.init() {
        Ok(_) => Ok(sd),
        Err(e) => Err(Fail::new(file!(), line!(), "init").with(format_args!("{e}"))),
    }
}

fn pattern(seed: u8) -> [u8; 512] {
    let mut b = [0u8; 512];
    for (i, v) in b.iter_mut().enumerate() {
        *v = (i as u8).wrapping_mul(7).wrapping_add(seed);
    }
    b
}

// ------------------------------------------------------------------ tests
fn clock_dividers_match_sdfat() -> TestResult {
    // 198 MHz root: /32 /16 = 386.7 kHz for start-up, /1 /8 = 24.75 MHz for data.
    ensure_eq!(clock_dividers(198_000_000, 400), (16, 15, 386));
    ensure_eq!(clock_dividers(198_000_000, 25_000), (0, 7, 24_750));
    ensure_eq!(clock_dividers(198_000_000, 50_000), (0, 3, 49_500));
    Ok(())
}

fn csd_sizes_v1_and_v2() -> TestResult {
    let v1_2gb = make_csd(&[(127, 126, 0), (73, 62, 4095), (49, 47, 7), (83, 80, 10)]);
    ensure_eq!(csd_blocks(v1_2gb), Ok(4_194_304)); // 2 GiB
    let v1_512mb = make_csd(&[(127, 126, 0), (73, 62, 1919), (49, 47, 7), (83, 80, 9)]);
    ensure_eq!(csd_blocks(v1_512mb), Ok(983_040)); // the "503 MB" card
    let v2 = make_csd(&[(127, 126, 1), (69, 48, 15159)]);
    ensure_eq!(csd_blocks(v2), Ok(15_523_840)); // ~7.9 GB
    ensure!(csd_blocks(make_csd(&[(127, 126, 2)])).is_err(), "SDUC isn't supported");
    ensure_eq!(reg_bits(v1_512mb, 73, 62), 1919);
    Ok(())
}

fn starts_the_512mb_pocket_card() -> TestResult {
    let mut sd = started(Kind::V2Sdsc)?;
    let info = some!(sd.info());
    ensure_eq!(info.blocks, 983_040);
    ensure!(info.version2 && !info.high_capacity, "{:?}", info);
    ensure_eq!(info.rca, 0xB368_0000);
    ensure_eq!(info.clock_khz, 24_750);
    ensure_eq!(info.kind(), "SDSC v2 (<=2 GB)");
    let fake = sd.registers();
    // the start-up order, with ACMD41 repeated while the card powers up
    let order: &[u8] = &[0, 8, 55, 41, 55, 41, 55, 41, 55, 41, 2, 3, 9, 7, 55, 6, 16];
    ensure_eq!(fake.commands().as_slice(), order);
    ensure_eq!(fake.arg_of(8), Some(0x1AA));
    ensure_eq!(fake.arg_of(41), Some(0x4030_0000)); // asks for high capacity; card says no
    ensure_eq!(fake.arg_of(7), Some(0xB368_0000));
    ensure!(fake.bus_4bit_requested, "ACMD6 asked for a 4-bit bus");
    ensure_eq!(fake.prot & DTW_MASK, DTW_4BIT);
    ensure_eq!(fake.prot & EMODE_MASK, EMODE_LITTLE);
    ensure_eq!(fake.sys & (SDCLKFS_MASK | DVS_MASK), 7 << 4); // /1 /8
    Ok(())
}

fn starts_an_sdhc_card_with_block_addresses() -> TestResult {
    let mut sd = started(Kind::Sdhc)?;
    let info = some!(sd.info());
    ensure!(info.high_capacity, "SDHC answers CCS = 1");
    ensure_eq!(info.blocks, 15_523_840);
    let data = pattern(3);
    ensure!(sd.write_blocks(5, [&data].into_iter()).is_ok());
    ensure_eq!(sd.registers().arg_of(24), Some(5)); // block number, not bytes
    Ok(())
}

fn starts_an_old_v1_card_without_cmd8() -> TestResult {
    let mut sd = started(Kind::V1)?;
    let info = some!(sd.info());
    ensure!(!info.version2 && !info.high_capacity, "{:?}", info);
    ensure_eq!(sd.registers().arg_of(41), Some(0x0030_0000)); // no high-capacity bit
    Ok(())
}

fn reports_a_missing_card() -> TestResult {
    let mut sd = Sdio::new(FakeUsdhc::new(Kind::Missing), SdioConfig::default());
    let err = sd.init();
    // CMD0 has no answer by design and CMD8 silence means "v1 card", so the
    // first command that must be answered is CMD55.
    ensure_eq!(err, Err(SdError::NoResponse(55)));
    let mut text: heapless::String<256> = heapless::String::new();
    let _ = core::fmt::write(&mut text, format_args!("{}", SdError::NoResponse(55)));
    ensure!(text.contains("pushed in"), "says what to check: {text}");
    ensure!(sd.info().is_none());
    Ok(())
}

fn writes_and_reads_back_one_and_many_blocks() -> TestResult {
    let mut sd = started(Kind::V2Sdsc)?;
    let one = pattern(1);
    ensure_eq!(sd.write_blocks(3, [&one].into_iter()), Ok(()));
    ensure_eq!(sd.registers().arg_of(24), Some(3 * 512)); // SDSC: byte address
    let many = [pattern(10), pattern(11), pattern(12)];
    ensure_eq!(sd.write_blocks(4, many.iter()), Ok(()));
    ensure_eq!(sd.registers().arg_of(25), Some(4 * 512));
    let mix = sd.registers().mix;
    ensure_eq!(mix & (MSBSEL | BCEN | AC12EN), MSBSEL | BCEN | AC12EN);
    ensure_eq!(mix & 0x8000_0000, 0x8000_0000); // bits above the low byte are kept
    ensure_eq!(sd.registers().blk_att, (3 << 16) | 512);

    let mut back = [[0u8; 512]; 4];
    ensure_eq!(sd.read_blocks(3, back.iter_mut()), Ok(()));
    ensure_eq!(sd.registers().arg_of(18), Some(3 * 512));
    ensure!(back[0] == one, "block 3 read back");
    for i in 0..3 {
        ensure!(back[i + 1] == many[i], "block {} read back", 4 + i);
    }
    let mut single = [[0u8; 512]; 1];
    ensure_eq!(sd.read_blocks(5, single.iter_mut()), Ok(()));
    ensure_eq!(sd.registers().arg_of(17), Some(5 * 512));
    ensure!(single[0] == many[1]);
    ensure_eq!(sd.registers().mix & DTDSEL, DTDSEL);
    Ok(())
}

fn waits_while_the_card_is_busy() -> TestResult {
    let mut sd = started(Kind::Sdhc)?;
    sd.registers().busy_after_write = 50;
    let data = pattern(9);
    ensure_eq!(sd.write_blocks(1, [&data].into_iter()), Ok(()));
    ensure_eq!(sd.registers().busy_reads, 0); // returned only after DAT0 went high
    sd.registers().busy_after_write = u32::MAX;
    ensure_eq!(sd.write_blocks(2, [&data].into_iter()), Err(SdError::BusyTimeout));
    sd.registers().busy_reads = 0;
    Ok(())
}

fn data_error_resets_and_next_transfer_works() -> TestResult {
    let mut sd = started(Kind::V2Sdsc)?;
    let data = pattern(4);
    ensure_eq!(sd.write_blocks(2, [&data].into_iter()), Ok(()));
    sd.registers().fail_next_data = 1 << 21; // data CRC error
    let mut back = [[0u8; 512]; 2];
    ensure_eq!(sd.read_blocks(2, back.iter_mut()), Err(SdError::Data(1 << 21)));
    ensure_eq!(*some!(sd.registers().commands().last()), 12); // stopped the card with CMD12
    ensure_eq!(sd.read_blocks(2, back[..1].iter_mut()), Ok(()));
    ensure!(back[0] == data);
    Ok(())
}

fn refuses_out_of_range_and_unstarted() -> TestResult {
    let mut fresh = Sdio::new(FakeUsdhc::new(Kind::Sdhc), SdioConfig::default());
    let mut b = [[0u8; 512]; 1];
    ensure_eq!(fresh.read_blocks(0, b.iter_mut()), Err(SdError::NotInitialized));
    let mut sd = started(Kind::V2Sdsc)?;
    ensure_eq!(sd.read_blocks(983_040, b.iter_mut()), Err(SdError::OutOfRange));
    ensure_eq!(sd.read_blocks(983_039, b.iter_mut()), Ok(()));
    Ok(())
}
