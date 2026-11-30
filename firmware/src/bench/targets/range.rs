//! bench_range: the VL53L1X rangefinder on the sensor I2C bus (XSHUT on pin 32).

use autopilot::drivers::i2c::{I2C_FIELDS, I2C_STREAM};
use autopilot::drivers::vl53l1x::{Vl53l1x, Vl53l1xConfig};
use autopilot::messages::{RangeSample, Sample};
use teensy4_bsp::hal::gpio::Output;

use crate::bench::i2c_target::{BenchI2c, I2cTarget};
use crate::bench::Hw;

pub struct Device;

impl BenchI2c for Device {
    type Dev = Vl53l1x<Output>;
    type Config = Vl53l1xConfig;
    const NAME: &'static str = "bench_range";
    const DEVICE: &'static str = "range";
    const SCHEMAS: &'static [(&'static str, &'static str)] = &[
        (RangeSample::STREAM, RangeSample::FIELDS),
        (I2C_STREAM, I2C_FIELDS),
    ];
    fn create(hw: &mut Hw) -> Vl53l1x<Output> {
        Vl53l1x::new(hw.xshut.take().expect("XSHUT pin"))
    }
    fn configure(dev: &mut Vl53l1x<Output>, cfg: &Vl53l1xConfig) {
        dev.configure(cfg);
    }
}

pub type Target = I2cTarget<Device>;
