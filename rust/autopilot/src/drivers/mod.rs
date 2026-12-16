//! Peripheral drivers. Rules (same as the C++ version):
//!
//! * `begin()`/`poll()` never block for long; slow sequences are split into steps.
//! * A driver is used by exactly one task, which passes it its bus on every call.
//!   Drivers own no bus, so they need no locks and are easy to test with fakes.
//! * Drivers know nothing about tasks, logging or other drivers. They keep a copy
//!   of their config (`configure()`), take `now`, and publish samples.
//! * I2C drivers implement [`i2c::I2cDriver`] and are run by an [`i2c::I2cManager`],
//!   which owns the bus, schedules them and keeps per-device bus statistics.
//!
//! Adding a peripheral: see docs/ADDING_A_PERIPHERAL.md.

pub mod bno085;
pub mod device;
pub mod gps;
pub mod i2c;
pub mod ms4525do;
pub mod ms5611;
pub mod radio;
pub mod sdio;
pub mod servo;
pub mod vl53l1x;

pub use device::{ByteStream, DeviceInfo, PortStats, Slot};
pub use i2c::{I2cDevice, I2cDriver, I2cManager};
