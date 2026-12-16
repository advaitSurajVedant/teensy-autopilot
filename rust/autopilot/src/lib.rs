//! Hardware-independent autopilot code.
//!
//! Nothing in this crate touches a Teensy peripheral. Drivers are generic over
//! `embedded-hal` I2C or the small [`drivers::ByteStream`] trait (UARTs), so the
//! same code runs in the firmware (`firmware/`) and in tests on a PC.
//!
//! **Every part is a folder with the same two files:**
//!
//! ```text
//! <part>/mod.rs     what it does (top comment), its settings (Config), the code
//! <part>/tests.rs   its tests: run on the PC with `cargo test`, and on the Teensy
//!                   with `python tools/test.py <part> --board`
//! ```
//!
//! | area | parts | what |
//! |---|---|---|
//! | [`app`] | app | one whole autopilot cycle: wires the stages below together |
//! | [`estimation`] | ahrs | sensors -> vehicle state |
//! | [`modes`] | modes | events + rule table -> flight state (armed? which control mode?) |
//! | [`control`] | pid, sticks, laws, mixer, layered | state + pilot + mode -> actuator demands |
//! | [`outputs`] | outputs | actuator demands -> pulse widths (servo calibration) |
//! | [`drivers`] | device, i2c, bno085, ms5611, ms4525do, vl53l1x, gps, radio, sdio, servo | one folder per peripheral |
//! | [`services`] | console, telemetry, health_report | USB console, MAVLink, health lines |
//! | [`core`] | time, health, params, log_line | building blocks used everywhere |
//! | [`messages`] | | plain data passed between parts (no logic, so no tests) |
//! | `testkit` | testkit | the test helpers: `ensure!` macros, fakes, the board, the runner |
#![cfg_attr(not(test), no_std)]

pub mod app;
pub mod control;
pub mod core;
pub mod drivers;
pub mod estimation;
pub mod messages;
pub mod modes;
pub mod outputs;
pub mod services;

#[cfg(any(test, feature = "testkit"))]
pub mod testkit;

/// Every part's tests, in the order the Teensy runs them (`tools/test.py --board`).
/// `cargo test` fails if a part is missing from this list. (The firmware adds its
/// own board-only parts, such as `platform/clock`, in `firmware/src/selftest/`.)
#[cfg(any(test, feature = "testkit"))]
#[rustfmt::skip]
pub const ALL_TESTS: &[testkit::Part] = &[
    // building blocks
    testkit::tests::PART,
    core::time::tests::PART,
    core::health::tests::PART,
    core::params::tests::PART,
    core::log_line::tests::PART,
    // drivers
    drivers::device::tests::PART,
    drivers::i2c::tests::PART,
    drivers::bno085::tests::PART,
    drivers::ms5611::tests::PART,
    drivers::ms4525do::tests::PART,
    drivers::vl53l1x::tests::PART,
    drivers::gps::tests::PART,
    drivers::radio::tests::PART,
    drivers::sdio::tests::PART,
    drivers::servo::tests::PART,
    // the autopilot cycle, stage by stage
    estimation::ahrs::tests::PART,
    modes::tests::PART,
    control::pid::tests::PART,
    control::sticks::tests::PART,
    control::laws::tests::PART,
    control::mixer::tests::PART,
    control::layered::tests::PART,
    outputs::tests::PART,
    // services
    services::console::tests::PART,
    services::telemetry::tests::PART,
    services::health_report::tests::PART,
    // everything together
    app::tests::PART,
];
