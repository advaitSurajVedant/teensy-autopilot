//! The I2C bus manager: one owner for the bus, and a scheduler for the devices on it.
//!
//! ```text
//!   sensors task ──run()──▶ I2cManager ──poll(bus, now)──▶ each I2cDriver that is due
//!                              │   owns the bus (wrapped in CountingBus)
//!                              │   knows when each device wants the bus next
//!                              └── counts transactions / errors / time per device
//! ```
//!
//! A driver never holds the bus. It gets `&mut bus` for one `poll()`, does a short
//! piece of work, and returns *when it wants to run again* (e.g. "read the baro
//! conversion in 9 ms"). The manager runs whichever devices are due, earliest
//! first, and tells the task how long it can sleep.
//!
//! Devices are passed to every call as `&mut [&mut dyn I2cDriver]` rather than
//! stored, so the task can read samples from the drivers between calls.

use embedded_hal::i2c::{ErrorType, I2c, Operation};

use super::DeviceInfo;
use crate::core::{Duration, Instant, LogLine, LogOutput};

/// The bus-independent part of an I2C driver.
pub trait I2cDevice: DeviceInfo {
    /// 7-bit address (checked for clashes at startup).
    fn address(&self) -> u8;
    /// (Re)starts the device with its stored config. No bus traffic: the first
    /// `poll()` does the work.
    fn begin(&mut self, now: Instant);
    /// `restart <name>` from the console: a full re-initialisation (reset and
    /// configure), even where `begin` would only re-send settings.
    fn restart(&mut self, now: Instant) {
        self.begin(now);
    }
}

/// An I2C device driver run by [`I2cManager`] on a bus of type `B`.
pub trait I2cDriver<B: I2c>: I2cDevice {
    /// Talks to the device if it has something to do. Returns when it wants to be
    /// polled again. Must be short (a few transactions).
    fn poll(&mut self, bus: &mut B, now: Instant) -> Instant;
}

/// Wraps the real bus and counts what the current device does with it.
pub struct CountingBus<B> {
    inner: B,
    transactions: u32,
    errors: u32,
}

impl<B> CountingBus<B> {
    fn take_counts(&mut self) -> (u32, u32) {
        let c = (self.transactions, self.errors);
        self.transactions = 0;
        self.errors = 0;
        c
    }
}

impl<B: I2c> ErrorType for CountingBus<B> {
    type Error = B::Error;
}

impl<B: I2c> I2c for CountingBus<B> {
    fn transaction(&mut self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), Self::Error> {
        self.transactions += 1;
        let r = self.inner.transaction(address, ops);
        if r.is_err() {
            self.errors += 1;
        }
        r
    }
}

/// The driver type the manager runs on bus `B`.
pub type Device<'a, B> = &'a mut dyn I2cDriver<CountingBus<B>>;

/// Bus statistics of one device.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DeviceStats {
    pub transactions: u32,
    pub errors: u32,
    pub polls: u32,
    /// Longest single poll since the last report.
    pub max_poll: Duration,
    /// Bus time used since the last report.
    pub busy: Duration,
}

pub const I2C_STREAM: &str = "i2c";
pub const I2C_FIELDS: &str = "device,addr,transactions,errors,max_poll_us,load_pct";

/// Longest the task may sleep, so health updates keep running even if every
/// device is idle.
const MAX_SLEEP: Duration = Duration::from_ms(10);
/// Addresses probed by `scan()` (0x00-0x07 and 0x78-0x7F are reserved).
const SCAN_FIRST: u8 = 0x08;
const SCAN_LAST: u8 = 0x77;

#[derive(Debug, PartialEq, Eq)]
pub struct AddressClash {
    pub first: &'static str,
    pub second: &'static str,
    pub address: u8,
}

pub struct I2cManager<B, const N: usize> {
    bus: CountingBus<B>,
    clock: fn() -> Instant,
    next: [Instant; N],
    stats: [DeviceStats; N],
    report_start: Instant,
}

impl<B: I2c, const N: usize> I2cManager<B, N> {
    /// `clock` gives the current time; it times each device's polls.
    pub fn new(bus: B, clock: fn() -> Instant) -> Self {
        Self {
            bus: CountingBus {
                inner: bus,
                transactions: 0,
                errors: 0,
            },
            clock,
            next: [Instant::ZERO; N],
            stats: [DeviceStats::default(); N],
            report_start: Instant::ZERO,
        }
    }

    /// Two devices on one address can't both work. Call once at startup.
    pub fn check(devices: &[Device<'_, B>; N]) -> Result<(), AddressClash> {
        for i in 0..N {
            for j in 0..i {
                if devices[i].address() == devices[j].address() {
                    return Err(AddressClash {
                        first: devices[j].name(),
                        second: devices[i].name(),
                        address: devices[i].address(),
                    });
                }
            }
        }
        Ok(())
    }

    /// Starts every device.
    pub fn begin(&mut self, devices: &mut [Device<'_, B>; N]) {
        let now = (self.clock)();
        for (i, d) in devices.iter_mut().enumerate() {
            d.begin(now);
            self.next[i] = now;
        }
        self.report_start = now;
    }

    /// Restarts the device called `name` ("all" = every device). Returns false
    /// if no device has that name.
    pub fn restart(&mut self, devices: &mut [Device<'_, B>; N], name: &str) -> bool {
        let now = (self.clock)();
        let mut found = false;
        for (i, d) in devices.iter_mut().enumerate() {
            if name == "all" || name == d.name() {
                d.restart(now);
                self.next[i] = now;
                found = true;
            }
        }
        found
    }

    /// Polls every device that is due, earliest first (each at most once), then
    /// updates their health. Returns when the next device is due.
    pub fn run(&mut self, devices: &mut [Device<'_, B>; N]) -> Instant {
        let start = (self.clock)();
        let mut done = [false; N];
        loop {
            let now = (self.clock)();
            let due = (0..N)
                .filter(|&i| !done[i] && self.next[i] <= now)
                .min_by_key(|&i| self.next[i]);
            let Some(i) = due else { break };
            done[i] = true;
            let wanted = devices[i].poll(&mut self.bus, now);
            let end = (self.clock)();
            let (transactions, errors) = self.bus.take_counts();
            let s = &mut self.stats[i];
            s.transactions = s.transactions.wrapping_add(transactions);
            s.errors = s.errors.wrapping_add(errors);
            s.polls = s.polls.wrapping_add(1);
            s.busy = s.busy + (end - now);
            s.max_poll = s.max_poll.max(end - now);
            self.next[i] = wanted;
        }
        let now = (self.clock)();
        for d in devices.iter_mut() {
            d.update_health(now);
        }
        let earliest = self.next.iter().copied().min().unwrap_or(now);
        earliest.min(start + MAX_SLEEP)
    }

    pub fn stats(&self) -> &[DeviceStats; N] {
        &self.stats
    }

    /// One `i2c` line per device: counters since start, worst poll and share of
    /// bus time since the previous report. Resets the per-report figures.
    pub fn report(&mut self, devices: &[Device<'_, B>; N], out: &mut dyn LogOutput) {
        let now = (self.clock)();
        let window = (now - self.report_start).as_us().max(1) as f32;
        for (d, s) in devices.iter().zip(self.stats.iter_mut()) {
            let mut l = LogLine::start(I2C_STREAM, now);
            l.s(d.name())
                .u(d.address() as u32)
                .u(s.transactions)
                .u(s.errors)
                .u(s.max_poll.as_us() as u32)
                .f(s.busy.as_us() as f32 * 100.0 / window, 1);
            out.line(&mut l);
            s.busy = Duration::ZERO;
            s.max_poll = Duration::ZERO;
        }
        self.report_start = now;
    }

    /// Addresses that ACK an address-only write (for bring-up: "is it wired?").
    /// Do not read payload bytes: a scan must not consume a sensor's protocol data.
    pub fn scan(&mut self) -> heapless::Vec<u8, 32> {
        let mut found = heapless::Vec::new();
        for addr in SCAN_FIRST..=SCAN_LAST {
            if self.bus.inner.write(addr, &[]).is_ok() {
                let _ = found.push(addr);
            }
        }
        found
    }

    /// The bus itself (for hardware-specific things such as error counters).
    pub fn bus(&self) -> &B {
        &self.bus.inner
    }
}

/// Writes the result of [`I2cManager::scan`] as `#i2c_scan,<t>,0x28,0x29,...`.
pub fn log_scan(found: &[u8], now: Instant, out: &mut dyn LogOutput) {
    let mut l = LogLine::start("#i2c_scan", now);
    if found.is_empty() {
        l.s("none");
    }
    for a in found {
        l.fmt(format_args!(",0x{:02X}", a));
    }
    out.line(&mut l);
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;

/// Open-drain lines temporarily owned by bus recovery, never push-pull high.
pub trait RecoveryLines {
    fn scl(&mut self, high: bool);
    fn sda(&mut self, high: bool);
    fn levels(&self) -> (bool, bool); // SCL, SDA
    fn delay(&mut self); // at least 5 us
}

/// Clock out a partial slave transfer, then generate STOP. Bounded even if a
/// device holds SCL low. Used after a warm reset or failed transaction.
pub fn clear_bus(lines: &mut impl RecoveryLines) -> bool {
    lines.sda(true);
    lines.scl(true);
    lines.delay();
    for _ in 0..9 {
        let (scl, sda) = lines.levels();
        if scl && sda { break; }
        lines.scl(false);
        lines.delay();
        lines.scl(true);
        for _ in 0..20 {
            if lines.levels().0 { break; }
            lines.delay();
        }
        if !lines.levels().0 { return false; }
        lines.delay();
    }
    if !lines.levels().1 { return false; }
    // STOP: SDA rises while SCL is high; first bring both low safely.
    lines.scl(false);
    lines.sda(false);
    lines.delay();
    lines.scl(true);
    for _ in 0..20 {
        if lines.levels().0 { break; }
        lines.delay();
    }
    if !lines.levels().0 { lines.sda(true); return false; }
    lines.delay();
    lines.sda(true);
    lines.delay();
    lines.levels() == (true, true)
}
