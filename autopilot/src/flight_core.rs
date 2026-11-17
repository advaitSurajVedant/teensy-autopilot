//! The whole control pipeline for one cycle, without RTOS or hardware:
//! sensors -> estimator -> event detector -> state machine -> controller -> mixer -> pulses.
//! The control task calls [`FlightCore::step`]; tests call it directly.

use crate::algorithms::controller::{
    pilot_from_rc, Controller, FailsafeController, ManualController, StabilizeConfig,
    StabilizeController, StickMapConfig,
};
use crate::algorithms::estimator::{AhrsEstimator, AhrsEstimatorConfig, Estimator, SensorInputs};
use crate::algorithms::mixer::{self, MixerConfig, CHANNELS};
use crate::core::LogLine;
use crate::messages::{ControlOutput, ControlStatus, PilotInput, RcSample, VehicleState};
use crate::state_machine::{
    ControllerKind, Event, EventDetector, FlightState, RcMapConfig, StateMachine,
};

/// Settings of the flight pipeline (everything under sys.*, rc.*, est.*, stab.*, outN.*).
#[derive(Clone, Copy, Debug, Default)]
pub struct FlightConfig {
    pub system: SystemConfig,
    pub rc: RcParams,
    pub estimator: AhrsEstimatorConfig,
    pub stabilize: StabilizeConfig,
    pub mixer: MixerConfig,
}
crate::impl_param_group!(FlightConfig {
    system,
    rc,
    estimator,
    stabilize,
    mixer
});

#[derive(Clone, Copy, Debug)]
pub struct SystemConfig {
    pub loop_hz: i32,
    pub require_airspeed: i32,
    pub require_gps: i32,
    pub console_arm: i32,
}
impl Default for SystemConfig {
    fn default() -> Self {
        Self {
            loop_hz: 100,
            require_airspeed: 1,
            require_gps: 0,
            console_arm: 0,
        }
    }
}
crate::impl_params!(SystemConfig {
    loop_hz: Int "sys.loop_hz" [20, 400] REBOOT "control loop rate",
    require_airspeed: Int "sys.req_air" [0, 1] LIVE "airspeed needed to arm",
    require_gps: Int "sys.req_gps" [0, 1] LIVE "GPS fix needed to arm",
    console_arm: Int "sys.console_arm" [0, 1] LIVE "allow arm from USB console",
});

/// RC channel mapping and thresholds.
#[derive(Clone, Copy, Debug, Default)]
pub struct RcParams {
    pub map: RcMapConfig,
    pub sticks: StickMapConfig,
}
crate::impl_params!(RcParams {
    map.throttle_ch: Int "rc.thr_ch" [1, 8] LIVE "throttle channel",
    map.arm_ch: Int "rc.arm_ch" [1, 8] LIVE "arm switch channel",
    map.mode_ch: Int "rc.mode_ch" [1, 8] LIVE "mode switch channel",
    map.timeout_ms: Int "rc.timeout_ms" [100, 5000] LIVE "RC lost after",
    map.throttle_low_us: Int "rc.thr_low_us" [900, 1300] LIVE "throttle 'low' below",
    sticks.roll_ch: Int "rc.roll_ch" [1, 8] LIVE "roll stick channel",
    sticks.pitch_ch: Int "rc.pitch_ch" [1, 8] LIVE "pitch stick channel",
    sticks.yaw_ch: Int "rc.yaw_ch" [1, 8] LIVE "yaw stick channel",
});

/// One state change (or refused arm/disarm), logged on the "state" stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StateEvent {
    pub from: FlightState,
    pub to: FlightState,
    pub event: Event,
    pub accepted: bool,
}
impl StateEvent {
    pub const STREAM: &'static str = "state";
    pub const FIELDS: &'static str = "from,event,to,result";
    pub fn log(&self, t_ms: u32) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, t_ms);
        l.s(self.from.as_str())
            .s(self.event.as_str())
            .s(self.to.as_str());
        l.s(if self.accepted { "ok" } else { "refused" });
        l
    }
}

#[derive(Default)]
pub struct Output {
    pub pulses: [u16; CHANNELS],
    pub state: VehicleState,
    pub status: ControlStatus,
    pub pilot: PilotInput,
    pub changes: heapless::Vec<StateEvent, 4>,
}

#[derive(Default)]
pub struct FlightCore {
    estimator: AhrsEstimator,
    detector: EventDetector,
    machine: StateMachine,
    manual: ManualController,
    stabilize: StabilizeController,
    failsafe: FailsafeController,
    state: VehicleState,
    last_step_ms: Option<u32>,
}

impl FlightCore {
    pub fn new() -> Self {
        Self::default()
    }

    /// Arm/disarm etc. from the console or a ground station.
    pub fn request(&mut self, e: Event) {
        self.detector.request(e);
    }

    pub fn state(&self) -> FlightState {
        self.machine.state()
    }

    fn controller(&mut self, kind: ControllerKind) -> Option<&mut dyn Controller> {
        match kind {
            ControllerKind::Manual => Some(&mut self.manual),
            ControllerKind::Stabilize => Some(&mut self.stabilize),
            ControllerKind::Failsafe => Some(&mut self.failsafe),
            ControllerKind::None => None,
        }
    }

    pub fn step(
        &mut self,
        cfg: &FlightConfig,
        input: &SensorInputs,
        rc: &RcSample,
        rc_age_ms: u32,
        now: u32,
        out: &mut Output,
    ) {
        let dt = self
            .last_step_ms
            .map_or(0.0, |t| now.wrapping_sub(t) as f32 / 1000.0);
        self.last_step_ms = Some(now);
        self.estimator.config = cfg.estimator;
        self.stabilize.config = cfg.stabilize;

        // 1. Estimate
        self.estimator.update(input, now, &mut self.state);

        // 2. Events -> state machine
        let sys = &cfg.system;
        let sensors_ready = input.imu_ok
            && input.baro_ok
            && (sys.require_airspeed == 0 || input.air_ok)
            && (sys.require_gps == 0 || self.state.gps_valid);
        let (conditions, events) =
            self.detector
                .update(&cfg.rc.map, rc, rc_age_ms, sensors_ready, input.imu_ok);
        out.changes.clear();
        for e in events {
            let before = self.machine.state();
            let changed = self.machine.dispatch(e, &conditions);
            let arm_related = matches!(e, Event::ArmRequest | Event::DisarmRequest);
            if changed || (arm_related && self.machine.last_rejected()) {
                let _ = out.changes.push(StateEvent {
                    from: before,
                    to: self.machine.state(),
                    event: e,
                    accepted: changed,
                });
            }
            if changed {
                let info = self.machine.info();
                if let Some(c) = self.controller(info.controller) {
                    c.reset();
                }
                if before == FlightState::Disarmed && info.outputs_armed {
                    self.estimator.reset_altitude_reference(); // altitude 0 = where we armed
                }
            }
        }

        // 3. Control
        let info = self.machine.info();
        out.pilot = pilot_from_rc(
            &rc.ch,
            &cfg.rc.sticks,
            cfg.rc.map.throttle_ch,
            conditions.rc_ok,
        );
        let state = self.state;
        let pilot = out.pilot;
        let command = self
            .controller(info.controller)
            .map_or(ControlOutput::default(), |c| c.update(&state, &pilot, dt));

        // 4. Mix
        out.pulses = mixer::mix(&cfg.mixer, &command, &out.pilot, info.outputs_armed);
        out.state = self.state;
        out.status = ControlStatus {
            t_ms: now,
            state: self.machine.state() as u8,
            armed: info.outputs_armed,
            out: command,
            ..out.status
        };
    }
}
