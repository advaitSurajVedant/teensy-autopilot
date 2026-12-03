//! What goes into and comes out of one autopilot cycle.

use crate::control::CHANNELS;
use crate::estimation::SensorInputs;
use crate::messages::{ControlStatus, PilotInput, RcSample, VehicleState};
use crate::modes::{Changes, Event, FlightState};

/// Everything the autopilot reads in one cycle (the firmware copies it out of
/// the shared data first).
#[derive(Clone, Debug, Default)]
pub struct Inputs {
    pub sensors: SensorInputs,
    /// Latest RC sample; None = never received.
    pub rc: Option<RcSample>,
    /// Arm/disarm etc. from the console or a ground station.
    pub requests: heapless::Vec<Event, 4>,
}

/// Everything the autopilot decided in one cycle.
#[derive(Clone, Debug, Default)]
pub struct Output {
    /// Servo/ESC pulses, µs (0 = no pulses).
    pub pulses: [u16; CHANNELS],
    pub vehicle: VehicleState,
    pub pilot: PilotInput,
    pub status: ControlStatus,
    pub mode: FlightState,
    /// State changes this cycle (for the log).
    pub changes: Changes,
}
