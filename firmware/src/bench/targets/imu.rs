//! bench_imu: the BNO085 IMU on the sensor I2C bus.

use autopilot::drivers::bno085::{Bno085, Bno085Config};
use autopilot::drivers::i2c::{I2C_FIELDS, I2C_STREAM};
use autopilot::messages::{ImuSample, Sample};

use crate::bench::i2c_target::{BenchI2c, I2cTarget};
use crate::bench::Hw;

pub struct Device;

impl BenchI2c for Device {
    type Dev = Bno085;
    type Config = Bno085Config;
    const NAME: &'static str = "bench_imu";
    const DEVICE: &'static str = "imu";
    const SCHEMAS: &'static [(&'static str, &'static str)] = &[
        (ImuSample::STREAM, ImuSample::FIELDS),
        (I2C_STREAM, I2C_FIELDS),
    ];
    fn create(_: &mut Hw) -> Bno085 {
        Bno085::new()
    }
    fn configure(dev: &mut Bno085, cfg: &Bno085Config) {
        dev.configure(cfg);
    }
}

pub type Target = I2cTarget<Device>;
