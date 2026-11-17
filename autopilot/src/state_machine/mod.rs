//! Table-driven flight state machine. The behaviour is in [`flight_rules`]:
//! `STATES` (what each state means) and `TRANSITIONS` (`from, event, guard, to`
//! rows, checked top to bottom). Add a transition = add a row. Add a state = add
//! it to [`FlightState`], give it a `STATES` row, and add rows that enter/leave it.

pub mod event_detector;
pub mod flight_rules;

pub use event_detector::{EventDetector, RcMapConfig};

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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControllerKind {
    None,
    Manual,
    Stabilize,
    Failsafe,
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

pub struct StateInfo {
    pub state: FlightState,
    pub name: &'static str,
    pub outputs_armed: bool,
    pub controller: ControllerKind,
}

pub fn state_info(s: FlightState) -> &'static StateInfo {
    flight_rules::STATES
        .iter()
        .find(|i| i.state == s)
        .unwrap_or(&flight_rules::STATES[0])
}

impl FlightState {
    pub fn as_str(self) -> &'static str {
        state_info(self).name
    }
}

pub struct StateMachine {
    table: &'static [Transition],
    state: FlightState,
    last_rejected: bool,
}

impl Default for StateMachine {
    fn default() -> Self {
        Self::new(flight_rules::TRANSITIONS)
    }
}

impl StateMachine {
    pub fn new(table: &'static [Transition]) -> Self {
        Self {
            table,
            state: FlightState::Boot,
            last_rejected: false,
        }
    }

    pub fn state(&self) -> FlightState {
        self.state
    }

    pub fn info(&self) -> &'static StateInfo {
        state_info(self.state)
    }

    /// True if the last event matched a row but its guard said no.
    pub fn last_rejected(&self) -> bool {
        self.last_rejected
    }

    /// Applies the first matching row; returns true if the state changed.
    pub fn dispatch(&mut self, e: Event, c: &Conditions) -> bool {
        self.last_rejected = false;
        for t in self.table {
            if t.event != e || t.from.is_some_and(|f| f != self.state) || t.to == self.state {
                continue;
            }
            if let Some(guard) = t.guard {
                if !guard(c) {
                    self.last_rejected = true;
                    continue;
                }
            }
            self.state = t.to;
            self.last_rejected = false;
            return true;
        }
        false
    }
}
