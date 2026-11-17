//! Peripheral drivers. Rules (same as the C++ branch):
//!
//! * `begin()`/`poll()` never block for long; slow sequences are split into steps.
//! * A driver is used by exactly one task, which passes it its bus on every call.
//!   Drivers own no bus, so they need no locks and are easy to test with fakes.
//! * Drivers know nothing about tasks, logging or other drivers. They take
//!   `now_ms` and the current config, and publish samples.
//!
//! Adding a peripheral: see docs/ADDING_A_PERIPHERAL.md.

pub mod bno085;
pub mod device;
pub mod gps;
pub mod ms4525do;
pub mod ms5611;
pub mod radio;
pub mod servo;
pub mod vl53l1x;

pub use device::{ByteStream, DeviceInfo, Slot};
