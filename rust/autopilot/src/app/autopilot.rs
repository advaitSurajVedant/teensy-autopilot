//! THE AUTOPILOT: one cycle, start to finish. Wiring only, no decisions here:
//! each line hands one stage's result to the next.
//!
//! ```text
//!   sensors ─▶ estimator ─▶ vehicle state ─┐
//!   RC ─────▶ events ─▶ state machine ─▶ mode ─┤
//!   RC ─────▶ sticks ─────────────────▶ pilot ─┴▶ control ─▶ actuators ─▶ outputs ─▶ µs pulses
//! ```
//!
//! Swap an algorithm by changing a type below; its parameters follow.

use super::config::AutopilotConfig;
use super::io::{Inputs, Output};
use crate::control::{sticks, Control, Layered, StandardLaws, SurfaceMixer};
use crate::core::{Duration, Instant};
use crate::estimation::{AhrsEstimator, Estimator};
use crate::messages::ControlStatus;
use crate::modes::{events, EventDetector, FlightState, StateMachine};
use crate::outputs;

/// The estimator this autopilot uses.
pub type FlightEstimator = AhrsEstimator;
/// The control this autopilot uses: a control law + a mixer. A single combined
/// algorithm would replace this with its own type implementing `Control`.
pub type FlightControl = Layered<StandardLaws, SurfaceMixer>;

#[derive(Default)]
pub struct Autopilot {
    estimator: FlightEstimator,
    events: EventDetector,
    modes: StateMachine,
    control: FlightControl,
    last_step: Option<Instant>,
}

impl Autopilot {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn mode(&self) -> FlightState {
        self.modes.state()
    }

    pub fn step(&mut self, cfg: &AutopilotConfig, input: &Inputs, now: Instant) -> Output {
        let dt = self.last_step.map_or(Duration::ZERO, |t| now - t);
        self.last_step = Some(now);

        // 1. Where are we?
        let vehicle = self.estimator.update(&cfg.estimator, &input.sensors, now);

        // 2. What should we be doing?
        let ready = events::sensors_ready(&cfg.arming, &input.sensors, &vehicle);
        let (conditions, events) = self.events.detect(
            &cfg.rc.map,
            input.rc.as_ref(),
            now,
            ready,
            input.sensors.imu_ok,
            &input.requests,
        );
        let was_armed = self.modes.info().armed;
        let changes = self.modes.handle(&events, &conditions);
        let mode = self.modes.info();
        if mode.armed && !was_armed {
            self.estimator.on_arm();
        }

        // 3. What do the actuators do?
        let rc = input.rc.unwrap_or_default();
        let pilot = sticks::pilot_from_rc(
            &rc.ch,
            &cfg.rc.sticks,
            cfg.rc.map.throttle_ch,
            conditions.rc_ok,
        );
        let actuators = self
            .control
            .update(&cfg.control, mode.control, &vehicle, &pilot, dt);
        let pulses = outputs::pulses(&cfg.outputs, &actuators, mode.armed);

        Output {
            pulses,
            vehicle,
            pilot,
            status: ControlStatus {
                t: now,
                state: mode.state as u8,
                armed: mode.armed,
                cmd: self.control.axis_command().unwrap_or_default(),
                ..Default::default()
            },
            mode: mode.state,
            changes,
        }
    }
}
