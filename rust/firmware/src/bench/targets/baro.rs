//! bench_baro: the MS5611 barometer on the sensor I2C bus.

use autopilot::drivers::i2c::{I2C_FIELDS, I2C_STREAM};
use autopilot::drivers::ms5611::{Ms5611, Ms5611Config};
use autopilot::messages::{BaroSample, Sample};

use crate::bench::i2c_target::{BenchI2c, I2cTarget};
use crate::bench::Hw;

pub struct Device;

impl BenchI2c for Device {
    type Dev = Ms5611;
    type Config = Ms5611Config;
    const NAME: &'static str = "bench_baro";
    const DEVICE: &'static str = "baro";
    const SCHEMAS: &'static [(&'static str, &'static str)] = &[
        (BaroSample::STREAM, BaroSample::FIELDS),
        (I2C_STREAM, I2C_FIELDS),
    ];
    fn create(_: &mut Hw) -> Ms5611 {
        Ms5611::new()
    }
    fn configure(dev: &mut Ms5611, cfg: &Ms5611Config) {
        dev.configure(cfg);
    }
}

pub type Target = I2cTarget<Device>;
