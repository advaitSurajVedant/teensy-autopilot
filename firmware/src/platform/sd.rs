//! microSD in the Teensy 4.1's built-in slot, driven in SPI mode by toggling
//! the slot's pins (CS = DAT3, MOSI = CMD, MISO = DAT0, SCK = CLK) and using the
//! `embedded-sdmmc` FAT library. This is slower than the C++ branch's 4-bit SDIO
//! (roughly 0.3-1 MB/s instead of 10+), which is plenty for logging, and much
//! simpler than a hand-written SDIO driver.
//!
//! Same files as the C++ branch: LOGnnnn.CSV per boot, PARAMS.TXT for settings.

use core::fmt::Write as _;

use autopilot::core::params::Params;
use autopilot::core::{Duration, Instant, LogLine, LogOutput, SetResult};
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{ErrorType, Operation, SpiDevice};
use embedded_sdmmc::{
    Mode, RawDirectory, RawFile, RawVolume, SdCard, TimeSource, Timestamp, VolumeIdx, VolumeManager,
};
use teensy4_bsp::hal::gpio::{Input, Output};

use super::clock;

pub struct SdPins {
    pub cs: Output,
    pub mosi: Output,
    pub sck: Output,
    pub miso: Input,
    pub _dat1: Input,
    pub _dat2: Input,
}

/// SPI mode 0 on GPIO pins.
pub struct BitBangSpi {
    pins: SdPins,
    half_period_cycles: u32,
    init_deadline: Option<Instant>,
}

#[derive(Debug)]
pub struct InitTimeout;
impl embedded_hal::spi::Error for InitTimeout {
    fn kind(&self) -> embedded_hal::spi::ErrorKind { embedded_hal::spi::ErrorKind::Other }
}

const SLOW_HALF_PERIOD: u32 = 750; // ~400 kHz at 600 MHz, for card initialization

impl BitBangSpi {
    pub fn new(pins: SdPins) -> Self {
        pins.cs.set();
        pins.sck.clear();
        pins.mosi.set();
        Self {
            pins,
            half_period_cycles: SLOW_HALF_PERIOD,
            init_deadline: None,
        }
    }

    /// 80 clocks with CS high: puts the card into SPI mode.
    pub fn wake_card(&mut self) {
        self.init_deadline = Some(clock::now() + Duration::from_secs(2));
        self.half_period_cycles = SLOW_HALF_PERIOD;
        self.pins.cs.set();
        for _ in 0..10 {
            self.byte(0xFF);
        }
    }

    pub fn set_fast(&mut self) {
        self.init_deadline = None;
        self.half_period_cycles = 0; // as fast as the GPIO block toggles
    }

    fn byte(&mut self, out: u8) -> u8 {
        let mut input = 0u8;
        for bit in (0..8).rev() {
            if out & (1 << bit) != 0 {
                self.pins.mosi.set();
            } else {
                self.pins.mosi.clear();
            }
            cortex_m::asm::delay(self.half_period_cycles);
            self.pins.sck.set();
            input = (input << 1) | self.pins.miso.is_set() as u8;
            cortex_m::asm::delay(self.half_period_cycles);
            self.pins.sck.clear();
        }
        input
    }
}

impl ErrorType for BitBangSpi {
    type Error = InitTimeout;
}

impl SpiDevice for BitBangSpi {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), InitTimeout> {
        // The library's nested retry counts assume fast SPI. On this GPIO bus,
        // an absent card delayed USB startup and starved the console for tens
        // of seconds. Bound acquisition by real time, including all retries.
        if self.init_deadline.is_some_and(|deadline| clock::now() >= deadline) {
            self.pins.cs.set();
            return Err(InitTimeout);
        }
        self.pins.cs.clear();
        for op in operations {
            match op {
                Operation::Read(buf) => buf.iter_mut().for_each(|b| *b = self.byte(0xFF)),
                Operation::Write(buf) => buf.iter().for_each(|&b| {
                    self.byte(b);
                }),
                Operation::Transfer(read, write) => {
                    for i in 0..read.len().max(write.len()) {
                        let r = self.byte(*write.get(i).unwrap_or(&0xFF));
                        if let Some(slot) = read.get_mut(i) {
                            *slot = r;
                        }
                    }
                }
                Operation::TransferInPlace(buf) => buf.iter_mut().for_each(|b| *b = self.byte(*b)),
                Operation::DelayNs(ns) => clock::delay_us(*ns / 1000 + 1),
            }
        }
        self.pins.cs.set();
        self.byte(0xFF); // one extra byte with CS high releases MISO
        Ok(())
    }
}

pub struct Delay;
impl DelayNs for Delay {
    fn delay_ns(&mut self, ns: u32) {
        cortex_m::asm::delay(ns / 2 + 1); // 600 MHz: ~0.6 cycles per ns, rounded up
    }
}

/// No real-time clock: every file gets the same date.
pub struct NoClock;
impl TimeSource for NoClock {
    fn get_timestamp(&self) -> Timestamp {
        Timestamp {
            year_since_1970: 56,
            zero_indexed_month: 0,
            zero_indexed_day: 0,
            hours: 0,
            minutes: 0,
            seconds: 0,
        }
    }
}

type Card = SdCard<BitBangSpi, Delay>;

#[derive(Clone, Copy, Debug, Default)]
pub struct SdStats {
    pub t: Instant,
    pub ok: bool,
    pub bytes: u32,
    pub kbps: f32,
    pub max_write_us: u32,
    pub errors: u32,
    pub dropped: u32,
}
impl SdStats {
    pub const STREAM: &'static str = "sd";
    pub const FIELDS: &'static str = "ok,bytes,kbps,max_write_us,errors,dropped";
    pub fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.b(self.ok)
            .u(self.bytes)
            .f(self.kbps, 1)
            .u(self.max_write_us)
            .u(self.errors)
            .u(self.dropped);
        l
    }
}

const PARAMS_FILE: &str = "PARAMS.TXT";
const CHUNK: usize = 2048;

pub struct SdLogger {
    mgr: VolumeManager<Card, NoClock>,
    volume: Option<RawVolume>,
    root: Option<RawDirectory>,
    file: Option<RawFile>,
    name: heapless::String<16>,
    pending: heapless::Vec<u8, CHUNK>,
    ok: bool,
    bytes: u32,
    interval_bytes: u32,
    errors: u32,
    max_write_us: u32,
    last_flush: Instant,
    last_stats: Instant,
}

impl SdLogger {
    pub fn new(pins: SdPins) -> Self {
        let card = SdCard::new(BitBangSpi::new(pins), Delay);
        Self {
            mgr: VolumeManager::new(card, NoClock),
            volume: None,
            root: None,
            file: None,
            name: heapless::String::new(),
            pending: heapless::Vec::new(),
            ok: false,
            bytes: 0,
            interval_bytes: 0,
            errors: 0,
            max_write_us: 0,
            last_flush: Instant::ZERO,
            last_stats: Instant::ZERO,
        }
    }

    pub fn ok(&self) -> bool {
        self.ok
    }
    pub fn file_name(&self) -> &str {
        &self.name
    }

    fn mount(&mut self) -> bool {
        if self.root.is_some() {
            return true;
        }
        let card_ok = self.mgr.device(|card| {
            card.mark_card_uninit();
            card.spi(|s| s.wake_card());
            let ok = card.num_bytes().is_ok(); // initializes the card at low speed
            card.spi(|s| s.set_fast());
            ok
        });
        if !card_ok {
            return false;
        }
        let Ok(volume) = self.mgr.open_raw_volume(VolumeIdx(0)) else {
            return false;
        };
        match self.mgr.open_root_dir(volume) {
            Ok(root) => {
                self.volume = Some(volume);
                self.root = Some(root);
                true
            }
            Err(_) => {
                let _ = self.mgr.close_volume(volume);
                false
            }
        }
    }

    /// Mounts the card and opens a new LOGnnnn.CSV. Safe to call again after a failure.
    pub fn begin(&mut self) -> bool {
        self.ok = false;
        if let Some(f) = self.file.take() {
            let _ = self.mgr.close_file(f);
        }
        if !self.mount() {
            self.errors += 1;
            self.root = None;
            return false;
        }
        let root = self.root.unwrap();
        for i in 0..10_000u32 {
            self.name.clear();
            let _ = write!(self.name, "LOG{:04}.CSV", i);
            match self
                .mgr
                .open_file_in_dir(root, self.name.as_str(), Mode::ReadWriteCreate)
            {
                Ok(f) => {
                    self.file = Some(f);
                    self.ok = true;
                    break;
                }
                Err(embedded_sdmmc::Error::FileAlreadyExists) => continue,
                Err(_) => break,
            }
        }
        if !self.ok {
            self.errors += 1;
        }
        self.last_flush = clock::now();
        self.ok
    }

    fn write_pending(&mut self) {
        let Some(file) = self.file else { return };
        if self.pending.is_empty() {
            return;
        }
        let start = clock::now_us();
        let result = self.mgr.write(file, &self.pending);
        let took = (clock::now_us() - start) as u32;
        self.max_write_us = self.max_write_us.max(took);
        if result.is_err() {
            self.errors += 1;
            self.ok = false;
        }
        self.pending.clear();
    }

    pub fn write(&mut self, data: &[u8]) -> bool {
        if !self.ok {
            return false;
        }
        for chunk in data.chunks(CHUNK) {
            if self.pending.len() + chunk.len() > CHUNK {
                self.write_pending();
            }
            let _ = self.pending.extend_from_slice(chunk);
        }
        self.bytes = self.bytes.wrapping_add(data.len() as u32);
        self.interval_bytes = self.interval_bytes.wrapping_add(data.len() as u32);
        self.ok
    }

    pub fn flush_if_due(&mut self, now: Instant, every: Duration) {
        if !self.ok || now - self.last_flush < every {
            return;
        }
        self.last_flush = now;
        self.write_pending();
        if let Some(f) = self.file {
            let start = clock::now_us();
            if self.mgr.flush_file(f).is_err() {
                self.errors += 1;
                self.ok = false;
            }
            self.max_write_us = self.max_write_us.max((clock::now_us() - start) as u32);
        }
    }

    pub fn take_stats(&mut self, now: Instant) -> SdStats {
        let dt_ms = (now - self.last_stats).as_us() as f32 / 1000.0;
        let s = SdStats {
            t: now,
            ok: self.ok,
            bytes: self.bytes,
            kbps: if dt_ms > 0.0 {
                self.interval_bytes as f32 / dt_ms // bytes per ms = kB/s
            } else {
                0.0
            },
            max_write_us: self.max_write_us,
            errors: self.errors,
            dropped: 0,
        };
        self.interval_bytes = 0;
        self.max_write_us = 0;
        self.last_stats = now;
        s
    }

    pub fn save_params(&mut self, params: &dyn Params) -> bool {
        if !self.mount() {
            return false;
        }
        let root = self.root.unwrap();
        let Ok(f) = self
            .mgr
            .open_file_in_dir(root, PARAMS_FILE, Mode::ReadWriteCreateOrTruncate)
        else {
            return false;
        };
        let mut ok = self
            .mgr
            .write(
                f,
                b"# saved parameters, name=value (edit freely; unknown names are reported)\n",
            )
            .is_ok();
        for i in 0..params.count() {
            let mut line: heapless::String<48> = heapless::String::new();
            ok &= params.format_line(i, &mut line) && self.mgr.write(f, line.as_bytes()).is_ok();
        }
        ok &= self.mgr.close_file(f).is_ok();
        ok
    }

    /// Applies PARAMS.TXT; reports lines it couldn't apply. Returns lines applied.
    pub fn load_params(&mut self, params: &mut dyn Params, report: &mut dyn LogOutput) -> u32 {
        if !self.mount() {
            return 0;
        }
        let root = self.root.unwrap();
        let Ok(f) = self.mgr.open_file_in_dir(root, PARAMS_FILE, Mode::ReadOnly) else {
            return 0;
        };
        let mut text = [0u8; 8192];
        let n = self.mgr.read(f, &mut text).unwrap_or(0);
        let _ = self.mgr.close_file(f);
        let mut applied = 0;
        for line in core::str::from_utf8(&text[..n]).unwrap_or("").lines() {
            if line.trim().is_empty() || line.trim_start().starts_with('#') {
                continue;
            }
            match params.apply_line(line) {
                SetResult::Ok => applied += 1,
                r => {
                    let mut l = LogLine::new();
                    l.raw("#warn,PARAMS.TXT ")
                        .raw(r.as_str())
                        .raw(": ")
                        .raw(line);
                    report.line(&mut l);
                }
            }
        }
        applied
    }

    /// Writes `bytes` to SDTEST.BIN, reads it back and compares.
    /// Returns (ok, write kB/s, read kB/s).
    pub fn self_test(&mut self, bytes: u32) -> (bool, f32, f32) {
        if !self.mount() {
            return (false, 0.0, 0.0);
        }
        let root = self.root.unwrap();
        let pattern = |i: u32| (i.wrapping_mul(31).wrapping_add(7)) as u8;
        let Ok(f) = self
            .mgr
            .open_file_in_dir(root, "SDTEST.BIN", Mode::ReadWriteCreateOrTruncate)
        else {
            return (false, 0.0, 0.0);
        };
        let mut block = [0u8; 512];
        let start = clock::now_us();
        let mut done = 0u32;
        let mut ok = true;
        while done < bytes && ok {
            for (i, b) in block.iter_mut().enumerate() {
                *b = pattern(done + i as u32);
            }
            ok = self.mgr.write(f, &block).is_ok();
            done += 512;
        }
        ok &= self.mgr.close_file(f).is_ok();
        let write_kbps = bytes as f32 / ((clock::now_us() - start) as f32 / 1000.0);
        let Ok(f) = self
            .mgr
            .open_file_in_dir(root, "SDTEST.BIN", Mode::ReadOnly)
        else {
            return (false, write_kbps, 0.0);
        };
        let start = clock::now_us();
        done = 0;
        while done < bytes && ok {
            ok = self
                .mgr
                .read(f, &mut block)
                .map(|n| n == 512)
                .unwrap_or(false);
            ok &= block
                .iter()
                .enumerate()
                .all(|(i, &b)| b == pattern(done + i as u32));
            done += 512;
        }
        let read_kbps = bytes as f32 / ((clock::now_us() - start) as f32 / 1000.0);
        let _ = self.mgr.close_file(f);
        let _ = self.mgr.delete_entry_in_dir(root, "SDTEST.BIN");
        (ok, write_kbps, read_kbps)
    }
}
