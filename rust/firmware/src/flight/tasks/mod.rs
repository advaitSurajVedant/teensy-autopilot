//! One file per task. Each is a loop: wait for its time, read shared data,
//! call into the `autopilot` crate, publish the result. No flight logic here.

pub mod console;
pub mod control;
pub mod gps;
pub mod radio;
pub mod sd;
pub mod sensors;
