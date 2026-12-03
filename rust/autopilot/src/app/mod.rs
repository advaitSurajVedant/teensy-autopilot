//! The autopilot as one unit: [`autopilot::Autopilot::step`] runs a whole cycle.
//! The firmware's control task only feeds it [`io::Inputs`] and acts on its [`io::Output`].

pub mod autopilot;
pub mod config;
pub mod io;

pub use autopilot::{Autopilot, FlightControl, FlightEstimator};
pub use config::{AutopilotConfig, RcConfig, SystemConfig};
pub use io::{Inputs, Output};

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
