//! Flight controllers. The state machine picks one per state
//! ([`crate::state_machine::ControllerKind`]). To add one: implement
//! [`Controller`], add a `ControllerKind`, point a state at it in `flight_rules.rs`.

use super::pid::{Pid, PidGains};
use crate::messages::{ControlOutput, PilotInput, VehicleState};

pub trait Controller {
    /// Called when the controller becomes active.
    fn reset(&mut self) {}
    fn update(&mut self, state: &VehicleState, pilot: &PilotInput, dt: f32) -> ControlOutput;
}

/// Sticks straight to the surfaces.
#[derive(Default)]
pub struct ManualController;
impl Controller for ManualController {
    fn update(&mut self, _: &VehicleState, p: &PilotInput, _: f32) -> ControlOutput {
        ControlOutput {
            roll: p.roll,
            pitch: p.pitch,
            yaw: p.yaw,
            throttle: p.throttle,
        }
    }
}

/// Throttle cut, surfaces centred.
#[derive(Default)]
pub struct FailsafeController;
impl Controller for FailsafeController {
    fn update(&mut self, _: &VehicleState, _: &PilotInput, _: f32) -> ControlOutput {
        ControlOutput::default()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct StabilizeConfig {
    pub max_roll_deg: f32,
    pub max_pitch_deg: f32,
    pub roll_kp: f32,
    pub roll_ki: f32,
    pub roll_kd: f32,
    pub pitch_kp: f32,
    pub pitch_ki: f32,
    pub pitch_kd: f32,
}
impl Default for StabilizeConfig {
    fn default() -> Self {
        Self {
            max_roll_deg: 45.0,
            max_pitch_deg: 25.0,
            roll_kp: 0.8,
            roll_ki: 0.1,
            roll_kd: 0.05,
            pitch_kp: 0.8,
            pitch_ki: 0.1,
            pitch_kd: 0.05,
        }
    }
}
crate::impl_params!(StabilizeConfig {
    max_roll_deg: Float "stab.max_roll" [5, 80] LIVE "max bank angle, deg",
    max_pitch_deg: Float "stab.max_pitch" [5, 60] LIVE "max pitch angle, deg",
    roll_kp: Float "stab.roll_kp" [0, 10] LIVE "roll P",
    roll_ki: Float "stab.roll_ki" [0, 10] LIVE "roll I",
    roll_kd: Float "stab.roll_kd" [0, 2] LIVE "roll D (on gyro)",
    pitch_kp: Float "stab.pitch_kp" [0, 10] LIVE "pitch P",
    pitch_ki: Float "stab.pitch_ki" [0, 10] LIVE "pitch I",
    pitch_kd: Float "stab.pitch_kd" [0, 2] LIVE "pitch D (on gyro)",
});

/// Roll/pitch sticks command angles; PIDs hold them. Yaw/throttle pass through.
/// NOT flight-tested: tune on the bench first.
#[derive(Default)]
pub struct StabilizeController {
    pub config: StabilizeConfig,
    roll: Pid,
    pitch: Pid,
}

impl Controller for StabilizeController {
    fn reset(&mut self) {
        self.roll.reset();
        self.pitch.reset();
    }

    fn update(&mut self, s: &VehicleState, p: &PilotInput, dt: f32) -> ControlOutput {
        const DEG: f32 = core::f32::consts::PI / 180.0;
        let c = &self.config;
        let roll_gains = PidGains {
            kp: c.roll_kp,
            ki: c.roll_ki,
            kd: c.roll_kd,
            i_limit: 0.2,
            out_limit: 1.0,
        };
        let pitch_gains = PidGains {
            kp: c.pitch_kp,
            ki: c.pitch_ki,
            kd: c.pitch_kd,
            i_limit: 0.2,
            out_limit: 1.0,
        };
        ControlOutput {
            roll: self
                .roll
                .update(&roll_gains, p.roll * c.max_roll_deg * DEG - s.roll, s.p, dt),
            pitch: self.pitch.update(
                &pitch_gains,
                p.pitch * c.max_pitch_deg * DEG - s.pitch,
                s.q,
                dt,
            ),
            yaw: p.yaw,
            throttle: p.throttle,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct StickMapConfig {
    pub roll_ch: i32,
    pub pitch_ch: i32,
    pub yaw_ch: i32,
}
impl Default for StickMapConfig {
    fn default() -> Self {
        Self {
            roll_ch: 1,
            pitch_ch: 2,
            yaw_ch: 4,
        }
    }
}

/// RC microseconds -> normalized sticks.
pub fn pilot_from_rc(
    ch: &[u16; 8],
    map: &StickMapConfig,
    throttle_ch: i32,
    valid: bool,
) -> PilotInput {
    let pick = |n: i32| {
        if (1..=8).contains(&n) {
            ch[n as usize - 1]
        } else {
            1500
        }
    };
    let mut p = PilotInput {
        raw: *ch,
        valid,
        ..Default::default()
    };
    if valid {
        p.roll = ((pick(map.roll_ch) as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0);
        p.pitch = ((pick(map.pitch_ch) as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0);
        p.yaw = ((pick(map.yaw_ch) as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0);
        p.throttle = ((pick(throttle_ch) as f32 - 1000.0) / 1000.0).clamp(0.0, 1.0);
    }
    p
}
