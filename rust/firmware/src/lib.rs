//! Teensy 4.1 platform layer shared by the flight and bench firmware:
//! pin map, clock, USB serial console, interrupt-driven UARTs, I2C with a
//! stuck-bus timeout, software servo PWM, SD card logging.
#![no_std]

pub mod board;
pub mod build_info;
pub mod panic_handler;
pub mod platform;

/// The firmware's own board tests (hardware glue only the Teensy has). The
/// selftest firmware runs these after `autopilot::ALL_TESTS`.
#[cfg(feature = "selftest")]
pub const FIRMWARE_TESTS: &[autopilot::testkit::Part] = &[
    platform::clock::tests::PART,
    platform::i2c::tests::PART,
    platform::servo_pwm::tests::PART,
];
