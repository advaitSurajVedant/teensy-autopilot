//! The logger on the Teensy 4.1's built-in microSD slot, using the
//! `embedded-sdmmc` FAT16/FAT32 library on top of a block driver:
//!
//! * default: 4-bit SDIO on the uSDHC1 controller (`sdio.rs`, protocol in
//!   `autopilot::drivers::sdio`), like the C++ SdFat library;
//! * `--features sd-spi`: the older bit-banged SPI driver (`sd_spi.rs`).
//!
//! Same files as the C++ version: LOGnnnn.CSV per boot, PARAMS.TXT for settings.

use core::fmt::Write as _;

use autopilot::core::params::Params;
use autopilot::core::{Duration, Instant, LogLine, LogOutput, SetResult};
use embedded_sdmmc::{Mode, RawDirectory, RawFile, RawVolume, TimeSource, Timestamp, VolumeIdx, VolumeManager};

use super::clock;

#[cfg(feature = "sd-spi")]
pub use super::sd_spi::{Card, SdPins};
#[cfg(not(feature = "sd-spi"))]
pub use super::sdio::{SdPins, SdioCard as Card};

/// Start-up result text for the `#sd_diag` line.
pub type Diagnostic = heapless::String<256>;

/// What the logger needs from a card driver besides block access.
pub trait CardStart: embedded_sdmmc::BlockDevice + Sized {
    fn from_pins(pins: SdPins) -> Self;
    /// (Re)starts the card. Writes "card_mb=.. type=.. bus=.." or what failed.
    fn start(&mut self, diag: &mut Diagnostic) -> bool;
    /// "sdio4" or "spi".
    fn bus(&self) -> &'static str;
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
    pub diagnostic: Diagnostic,
    pending: heapless::Vec<u8, CHUNK>,
    ok: bool,
    bytes: u32,
    interval_bytes: u32,
    checksum: u32,
    errors: u32,
    max_write_us: u32,
    last_flush: Instant,
    last_stats: Instant,
}

impl SdLogger {
    pub fn new(pins: SdPins) -> Self {
        let card = Card::from_pins(pins);
        Self {
            mgr: VolumeManager::new(card, NoClock),
            volume: None,
            root: None,
            file: None,
            name: heapless::String::new(),
            diagnostic: heapless::String::new(),
            pending: heapless::Vec::new(),
            ok: false,
            bytes: 0,
            interval_bytes: 0,
            checksum: 2166136261,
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
        self.diagnostic.clear();
        let diagnostic = &mut self.diagnostic;
        if !self.mgr.device(|card| card.start(diagnostic)) {
            return false;
        }
        let volume = match self.mgr.open_raw_volume(VolumeIdx(0)) {
            Ok(v) => v,
            Err(e) => {
                let _ = write!(
                    self.diagnostic,
                    "volume:{:?} (needs FAT16/FAT32 in partition 1; exFAT cards are not supported)",
                    e
                );
                return false;
            }
        };
        match self.mgr.open_root_dir(volume) {
            Ok(root) => {
                self.volume = Some(volume);
                self.root = Some(root);
                let _ = write!(self.diagnostic, "mounted");
                true
            }
            Err(e) => {
                let _ = write!(self.diagnostic, "root_dir:{:?}", e);
                let _ = self.mgr.close_volume(volume);
                false
            }
        }
    }

    /// Forgets the card, so the next `mount()` starts it from scratch.
    fn unmount(&mut self) {
        if let Some(root) = self.root.take() {
            let _ = self.mgr.close_dir(root);
        }
        if let Some(volume) = self.volume.take() {
            let _ = self.mgr.close_volume(volume);
        }
    }

    /// Mounts the card and opens a new LOGnnnn.CSV. Safe to call again after a failure
    /// or `stop()`: the card may have been swapped since, so it's started from scratch.
    pub fn begin(&mut self) -> bool {
        self.ok = false;
        if !self.name.is_empty() {
            self.stop();
            self.unmount();
        }
        self.pending.clear();
        self.bytes = 0;
        self.interval_bytes = 0;
        self.checksum = 2166136261;
        if !self.mount() {
            self.errors += 1;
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
                if !self.ok { return false; }
            }
            let _ = self.pending.extend_from_slice(chunk);
        }
        for &byte in data {
            self.checksum = (self.checksum ^ byte as u32).wrapping_mul(16777619);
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

    /// Flush and close before removing power/card. Returns false on any write failure.
    pub fn stop(&mut self) -> bool {
        if self.file.is_none() { return true; }
        self.write_pending();
        let mut success = self.ok;
        if let Some(f) = self.file.take() {
            if self.mgr.close_file(f).is_err() {
                self.errors += 1;
                success = false;
            }
        }
        self.ok = false;
        success
    }

    /// Read the closed session back and compare its length and FNV-1a checksum.
    /// Refuses while writing. Never changes the file.
    pub fn verify(&mut self) -> (bool, u32) {
        if self.file.is_some() || self.name.is_empty() { return (false, 0); }
        let Some(root) = self.root else { return (false, 0); };
        let Ok(f) = self.mgr.open_file_in_dir(root, self.name.as_str(), Mode::ReadOnly)
            else { return (false, 0); };
        let mut block = [0u8; 512];
        let mut count = 0u32;
        let mut hash = 2166136261u32;
        let mut good = true;
        loop {
            match self.mgr.read(f, &mut block) {
                Ok(0) => break,
                Ok(n) => {
                    count = count.wrapping_add(n as u32);
                    for &byte in &block[..n] { hash = (hash ^ byte as u32).wrapping_mul(16777619); }
                }
                Err(_) => { good = false; break; }
            }
        }
        good &= self.mgr.close_file(f).is_ok();
        (good && count == self.bytes && hash == self.checksum, count)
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

    /// "sdio4" or "spi".
    pub fn bus(&mut self) -> &'static str {
        self.mgr.device(|card| card.bus())
    }

    /// Raw multi-block read speed straight off the card (no filesystem), kB/s.
    /// Read-only. SDIO only (the SPI driver reads one block per command).
    #[cfg(not(feature = "sd-spi"))]
    pub fn raw_read_kbps(&mut self, kib: u32) -> Option<f32> {
        if !self.mount() {
            return None;
        }
        self.mgr.device(|card| {
            let blocks = card.info().map(|i| i.blocks).unwrap_or(0);
            let count = (kib * 2).min(blocks);
            card.raw_read_kbps(0, count).ok()
        })
    }

    /// Writes a new TESTnnnn.BIN, reads it back and compares; existing files are preserved.
    /// Returns (ok, write kB/s, read kB/s).
    pub fn self_test(&mut self, bytes: u32) -> (bool, f32, f32) {
        if !self.mount() {
            return (false, 0.0, 0.0);
        }
        let root = self.root.unwrap();
        let pattern = |i: u32| (i.wrapping_mul(31).wrapping_add(7)) as u8;
        let mut name: heapless::String<16> = heapless::String::new();
        let mut created = None;
        for i in 0..10_000u32 {
            name.clear();
            let _ = write!(name, "TEST{:04}.BIN", i);
            match self.mgr.open_file_in_dir(root, name.as_str(), Mode::ReadWriteCreate) {
                Ok(f) => { created = Some(f); break; }
                Err(embedded_sdmmc::Error::FileAlreadyExists) => continue,
                Err(_) => return (false, 0.0, 0.0),
            }
        }
        let Some(f) = created else { return (false, 0.0, 0.0); };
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
            .open_file_in_dir(root, name.as_str(), Mode::ReadOnly)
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
        let _ = self.mgr.delete_entry_in_dir(root, name.as_str());
        (ok, write_kbps, read_kbps)
    }
}
