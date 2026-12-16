//! The device under test for the `bench` binary, chosen by a `bench-*` feature.
//! Every target implements [`BenchTarget`]; `bin/bench.rs` does the rest
//! (console, health reports, USB). Mirrors src/bench/bench_main.cpp in C++.
//!
//! | feature | file |
//! |---|---|
//! | bench-imu / -baro / -airspeed / -range | `targets/i2c.rs` (shared) + `targets/<device>.rs` |
//! | bench-gps | `targets/gps.rs` |
//! | bench-radio | `targets/radio.rs` |
//! | bench-sd | `targets/sd.rs` |
//! | bench-pwm | `targets/pwm.rs` |

use autopilot::core::params::Params;
use autopilot::core::{Health, Instant, LogLine, LogOutput};
use firmware::platform::{i2c::SensorBus, sd::SdPins, uart::UartPort};
use teensy4_bsp::hal::gpio::Output;

#[path = "targets/i2c.rs"]
#[allow(dead_code)]
pub mod i2c_target;

#[cfg(feature = "bench-airspeed")]
#[path = "targets/airspeed.rs"]
mod target;
#[cfg(feature = "bench-baro")]
#[path = "targets/baro.rs"]
mod target;
#[cfg(feature = "bench-gps")]
#[path = "targets/gps.rs"]
mod target;
#[cfg(feature = "bench-imu")]
#[path = "targets/imu.rs"]
mod target;
#[cfg(feature = "bench-pwm")]
#[path = "targets/pwm.rs"]
mod target;
#[cfg(feature = "bench-radio")]
#[path = "targets/radio.rs"]
mod target;
#[cfg(feature = "bench-range")]
#[path = "targets/range.rs"]
mod target;
#[cfg(feature = "bench-sd")]
#[path = "targets/sd.rs"]
mod target;

pub use target::Target;

/// Hardware the bench loop owns (UARTs/PWM/USB are reached through their global
/// slots). A target takes what it needs (e.g. the I2C bus) in `begin()`.
pub struct Hw {
    pub i2c: Option<SensorBus>,
    pub xshut: Option<Output>,
    pub gps: UartPort,
    pub radio: UartPort,
    pub sd: Option<SdPins>,
}

pub trait BenchTarget: Default {
    /// Firmware name, e.g. "bench_baro".
    const NAME: &'static str;
    /// Device name in health lines and `restart <device>`.
    const DEVICE: &'static str;
    fn schemas(&self) -> &'static [(&'static str, &'static str)];
    fn params(&mut self) -> &mut dyn Params;
    fn health(&self) -> Health;
    /// (Re)starts the device (also `restart <device>`).
    fn begin(&mut self, hw: &mut Hw, now: Instant, log: &mut dyn LogOutput);
    /// Called every millisecond.
    fn poll(&mut self, hw: &mut Hw, now: Instant, log: &mut dyn LogOutput, logging: bool);
    /// Firmware-specific console commands; return false if unknown.
    fn command(
        &mut self,
        _hw: &mut Hw,
        _args: &[&str],
        _now: Instant,
        _out: &mut dyn LogOutput,
    ) -> bool {
        false
    }
    fn help(&self) -> &'static [&'static str] {
        &[]
    }
}

/// Writes `line` if there is one and data logging is on.
pub fn log_line(log: &mut dyn LogOutput, line: Option<LogLine>, logging: bool) {
    if let (Some(mut l), true) = (line, logging) {
        log.line(&mut l);
    }
}
