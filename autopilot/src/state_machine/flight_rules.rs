//! THE FLIGHT LOGIC TABLES. Edit this file to change how the vehicle behaves.

use super::{Conditions, ControllerKind as C, Event as E, FlightState as S, StateInfo, Transition};

// Guards: small named predicates so the table reads like a sentence.
fn can_arm(c: &Conditions) -> bool {
    c.sensors_ready && c.rc_ok && c.throttle_low
}
fn throttle_low(c: &Conditions) -> bool {
    c.throttle_low
}
fn attitude_ok(c: &Conditions) -> bool {
    c.attitude_ok
}

#[rustfmt::skip]
pub static STATES: &[StateInfo] = &[
    //          state                 name                outputs              controller
    StateInfo { state: S::Boot,      name: "boot",      outputs_armed: false, controller: C::None },
    StateInfo { state: S::Preflight, name: "preflight", outputs_armed: false, controller: C::None },
    StateInfo { state: S::Disarmed,  name: "disarmed",  outputs_armed: false, controller: C::None },
    StateInfo { state: S::Manual,    name: "manual",    outputs_armed: true,  controller: C::Manual },
    StateInfo { state: S::Stabilize, name: "stabilize", outputs_armed: true,  controller: C::Stabilize },
    StateInfo { state: S::Failsafe,  name: "failsafe",  outputs_armed: true,  controller: C::Failsafe },
];

const fn row(from: S, event: E, guard: Option<fn(&Conditions) -> bool>, to: S) -> Transition {
    Transition {
        from: Some(from),
        event,
        guard,
        to,
    }
}

#[rustfmt::skip]
pub static TRANSITIONS: &[Transition] = &[
    //   from          event                guard                to
    row(S::Boot,      E::BootDone,        None,                S::Preflight),
    row(S::Preflight, E::SensorsReady,    None,                S::Disarmed),
    row(S::Disarmed,  E::SensorsLost,     None,                S::Preflight),
    row(S::Disarmed,  E::ArmRequest,      Some(can_arm),       S::Manual),

    // Mode switch (sent every cycle while RC is ok; ignored if already in that mode)
    row(S::Manual,    E::SelectStabilize, Some(attitude_ok),   S::Stabilize),
    row(S::Stabilize, E::SelectManual,    None,                S::Manual),
    row(S::Stabilize, E::SensorsLost,     None,                S::Manual),  // fall back to sticks

    // Disarming needs throttle low, except in failsafe (no sticks to check)
    row(S::Manual,    E::DisarmRequest,   Some(throttle_low),  S::Disarmed),
    row(S::Stabilize, E::DisarmRequest,   Some(throttle_low),  S::Disarmed),
    row(S::Failsafe,  E::DisarmRequest,   None,                S::Disarmed),

    // RC loss
    row(S::Manual,    E::RcLost,          None,                S::Failsafe),
    row(S::Stabilize, E::RcLost,          None,                S::Failsafe),
    row(S::Failsafe,  E::RcRestored,      None,                S::Manual),
];
