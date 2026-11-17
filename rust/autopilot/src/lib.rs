//! Hardware-independent autopilot code.
//!
//! Nothing in this crate touches a Teensy peripheral. Drivers are generic over
//! `embedded-hal` traits (I2C) or the small [`drivers::ByteStream`] trait (UARTs),
//! so the same code runs in the firmware (`firmware/`) and in host tests (`cargo test`).
//!
//! Layout mirrors the C++ branch one-to-one:
//! `core` (time, health, params, log lines), `messages`, `drivers`, `state_machine`,
//! `algorithms`, `services`, and [`flight_core`] (the whole control pipeline).
#![cfg_attr(not(test), no_std)]

pub mod algorithms;
pub mod core;
pub mod drivers;
pub mod flight_core;
pub mod messages;
pub mod services;
pub mod state_machine;
