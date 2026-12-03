//! Stabilize: roll/pitch sticks command bank and pitch angles; PIDs hold them.
//! Yaw and throttle pass through. NOT flight-tested: tune on the bench first.

use crate::control::pid::{Pid, PidGains};
use crate::core::Duration;
use crate::messages::{AxisCommand, PilotInput, VehicleState};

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

#[derive(Default)]
pub struct StabilizeLaw {
    roll: Pid,
    pitch: Pid,
}

impl StabilizeLaw {
    pub fn reset(&mut self) {
        self.roll.reset();
        self.pitch.reset();
    }

    pub fn update(
        &mut self,
        c: &StabilizeConfig,
        s: &VehicleState,
        p: &PilotInput,
        dt: Duration,
    ) -> AxisCommand {
        const DEG: f32 = core::f32::consts::PI / 180.0;
        let dt = dt.as_secs_f32();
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
        AxisCommand {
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
