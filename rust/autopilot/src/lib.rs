//! Hardware-independent autopilot code.
//!
//! Nothing in this crate touches a Teensy peripheral. Drivers are generic over
//! `embedded-hal` I2C or the small [`drivers::ByteStream`] trait (UARTs), so the
//! same code runs in the firmware (`firmware/`) and in host tests (`cargo test`).
//!
//! | module | what |
//! |---|---|
//! | [`app`] | the autopilot cycle: wires the stages below together |
//! | [`estimation`] | sensors -> vehicle state |
//! | [`modes`] | events + rule table -> flight state (armed? which control mode?) |
//! | [`control`] | state + pilot + mode -> actuator demands (law + mixer, or one algorithm) |
//! | [`outputs`] | actuator demands -> pulse widths (servo calibration, disarmed values) |
//! | [`drivers`] | one module per peripheral, plus the I2C bus manager |
//! | [`services`] | console, MAVLink telemetry, health reports |
//! | [`messages`] | data passed between all of the above |
//! | [`core`] | time (µs), health, parameters, log lines |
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
