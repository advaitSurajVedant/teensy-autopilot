//! bench_airspeed: the MS4525DO airspeed sensor on the sensor I2C bus.

use autopilot::drivers::i2c::{I2C_FIELDS, I2C_STREAM};
use autopilot::drivers::ms4525do::{Ms4525Config, Ms4525do};
use autopilot::messages::{AirspeedSample, Sample};

use crate::bench::i2c_target::{BenchI2c, I2cTarget};
use crate::bench::Hw;

pub struct Device;

impl BenchI2c for Device {
    type Dev = Ms4525do;
    type Config = Ms4525Config;
    const NAME: &'static str = "bench_airspeed";
    const DEVICE: &'static str = "airspeed";
    const SCHEMAS: &'static [(&'static str, &'static str)] = &[
        (AirspeedSample::STREAM, AirspeedSample::FIELDS),
        (I2C_STREAM, I2C_FIELDS),
    ];
    fn create(_: &mut Hw) -> Ms4525do {
        Ms4525do::new()
    }
    fn configure(dev: &mut Ms4525do, cfg: &Ms4525Config) {
        dev.configure(cfg);
    }
}

pub type Target = I2cTarget<Device>;
