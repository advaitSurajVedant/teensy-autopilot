//! Flight modes: which state the vehicle is in, and what each state means.
//!
//! * [`events`] turns this cycle's inputs (RC, sensor health, requests) into [`Event`]s.
//! * [`machine`] runs them through the rule table.
//! * [`rules`] IS the behaviour: `STATES` (what each state means: armed? which
//!   control mode?) and `TRANSITIONS` (`from, event, guard, to`, top to bottom).
//!   Add a transition = add a row. Add a state = add it to [`FlightState`], give
//!   it a `STATES` row, and add rows that enter/leave it.

pub mod events;
pub mod machine;
pub mod rules;

pub use events::{ArmingConfig, EventDetector, Events, RcMapConfig};
pub use machine::{Changes, StateEvent, StateMachine};

pub use crate::control::ControlMode;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum FlightState {
    #[default]
    Boot,
    /// Waiting for the required sensors.
    Preflight,
    /// Ready; outputs at their safe values.
    Disarmed,
    /// Armed; sticks go straight to the surfaces.
    Manual,
    /// Armed; the attitude controller holds the stick angles.
    Stabilize,
    /// Armed but RC lost: throttle cut, surfaces neutral.
    Failsafe,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    BootDone,
    SensorsReady,
    SensorsLost,
    ArmRequest,
    DisarmRequest,
    SelectManual,
    SelectStabilize,
    RcLost,
    RcRestored,
}

impl Event {
    pub fn as_str(self) -> &'static str {
        match self {
            Event::BootDone => "boot_done",
            Event::SensorsReady => "sensors_ready",
            Event::SensorsLost => "sensors_lost",
            Event::ArmRequest => "arm",
            Event::DisarmRequest => "disarm",
            Event::SelectManual => "select_manual",
            Event::SelectStabilize => "select_stabilize",
            Event::RcLost => "rc_lost",
            Event::RcRestored => "rc_restored",
        }
    }
}

/// Everything guards may look at; filled once per control cycle.
#[derive(Clone, Copy, Debug, Default)]
pub struct Conditions {
    pub sensors_ready: bool,
    pub attitude_ok: bool,
    pub rc_ok: bool,
    pub throttle_low: bool,
}

pub type Guard = fn(&Conditions) -> bool;

/// `from: None` matches any state.
pub struct Transition {
    pub from: Option<FlightState>,
    pub event: Event,
    pub guard: Option<Guard>,
    pub to: FlightState,
}

/// What a state means (one row of `rules::STATES`).
pub struct StateInfo {
    pub state: FlightState,
    pub name: &'static str,
    /// Outputs follow the control (true) or sit at their disarmed values (false).
    pub armed: bool,
    /// Which control mode runs in this state.
    pub control: ControlMode,
}

pub fn state_info(s: FlightState) -> &'static StateInfo {
    rules::STATES
        .iter()
        .find(|i| i.state == s)
        .unwrap_or(&rules::STATES[0])
}

impl FlightState {
    pub fn as_str(self) -> &'static str {
        state_info(self).name
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
