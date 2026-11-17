//! Time, health, parameters and log lines. No hardware.
pub mod health;
pub mod log_line;
pub mod params;
pub mod time;

pub use health::{Health, HealthState};
pub use log_line::{LogLine, LogOutput};
pub use params::{ParamInfo, ParamKind, Params, SetResult};
pub use time::{elapsed, time_reached, Periodic};
