//! Shared bench target for every I2C device: the driver is run by the same
//! `I2cManager` the flight firmware uses (one device on the bus), so the bench
//! also tests the scheduling, and logs per-device bus stats (`i2c` stream).
//! A device file only says which driver, which config and which sample.

use autopilot::core::params::Params;
use autopilot::core::{Duration, Health, Instant, LogOutput, Periodic};
use autopilot::drivers::i2c::{log_scan, CountingBus, Device, I2cDriver, I2cManager};
use autopilot::drivers::DeviceInfo;
use autopilot::services::console;
use firmware::platform::{clock, i2c::SensorBus};

use crate::bench::{log_line, BenchTarget, Hw};

/// What a device file provides.
pub trait BenchI2c {
    type Dev: I2cDriver<CountingBus<SensorBus>>;
    type Config: Params + Copy + Default;
    const NAME: &'static str;
    const DEVICE: &'static str;
    /// The device's sample stream, plus `(I2C_STREAM, I2C_FIELDS)`.
    const SCHEMAS: &'static [(&'static str, &'static str)];
    fn create(hw: &mut Hw) -> Self::Dev;
    fn configure(dev: &mut Self::Dev, cfg: &Self::Config);
}

pub struct I2cTarget<K: BenchI2c> {
    dev: Option<K::Dev>,
    cfg: K::Config,
    i2c: Option<I2cManager<SensorBus, 1>>,
    report: Periodic,
}

impl<K: BenchI2c> Default for I2cTarget<K> {
    fn default() -> Self {
        Self {
            dev: None,
            cfg: K::Config::default(),
            i2c: None,
            report: Periodic::new(Duration::from_secs(1)),
        }
    }
}

impl<K: BenchI2c> I2cTarget<K> {
    pub fn params_ref(&self) -> &dyn Params {
        &self.cfg
    }
}

impl<K: BenchI2c> BenchTarget for I2cTarget<K> {
    const NAME: &'static str = K::NAME;
    const DEVICE: &'static str = K::DEVICE;

    fn schemas(&self) -> &'static [(&'static str, &'static str)] {
        K::SCHEMAS
    }
    fn params(&mut self) -> &mut dyn Params {
        &mut self.cfg
    }
    fn health(&self) -> Health {
        self.dev.as_ref().map(|d| *d.health()).unwrap_or_default()
    }
    fn help(&self) -> &'static [&'static str] {
        &["i2c scan  (addresses that answer)"]
    }

    fn begin(&mut self, hw: &mut Hw, _: Instant, _: &mut dyn LogOutput) {
        if self.i2c.is_none() {
            if let Some(bus) = hw.i2c.take() {
                self.i2c = Some(I2cManager::new(bus, clock::now as fn() -> Instant));
            }
        }
        let dev = self.dev.get_or_insert_with(|| K::create(hw));
        K::configure(dev, &self.cfg);
        if let Some(i2c) = self.i2c.as_mut() {
            i2c.begin(&mut [dev as Device<'_, SensorBus>]);
        }
    }

    fn poll(&mut self, _: &mut Hw, now: Instant, log: &mut dyn LogOutput, logging: bool) {
        let (Some(dev), Some(i2c)) = (self.dev.as_mut(), self.i2c.as_mut()) else {
            return;
        };
        K::configure(dev, &self.cfg); // live parameters apply right away
        i2c.run(&mut [dev as Device<'_, SensorBus>]);
        log_line(log, dev.take_log_line(), logging);
        if self.report.ready(now) && logging {
            i2c.report(&[dev as Device<'_, SensorBus>], log);
        }
    }

    fn command(
        &mut self,
        _: &mut Hw,
        args: &[&str],
        now: Instant,
        out: &mut dyn LogOutput,
    ) -> bool {
        if args != ["i2c", "scan"] {
            return false;
        }
        match self.i2c.as_mut() {
            Some(i2c) => log_scan(&i2c.scan(), now, out),
            None => console::error(out, "no I2C bus"),
        }
        true
    }
}
