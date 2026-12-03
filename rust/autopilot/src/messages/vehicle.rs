//! Data passed between the estimator, control and telemetry.
use crate::core::{Instant, LogLine};

const RAD_TO_DEG: f32 = 57.29578;

/// Best estimate of the vehicle's state. Angles in radians, rates in rad/s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VehicleState {
    pub t: Instant,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub p: f32,
    pub q: f32,
    pub r: f32,
    /// Barometric, relative to the reference taken at boot / arming.
    pub alt_m: f32,
    pub airspeed_mps: f32,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub gps_alt_m: f32,
    pub groundspeed_mps: f32,
    pub course_deg: f32,
    pub attitude_valid: bool,
    pub altitude_valid: bool,
    pub airspeed_valid: bool,
    pub gps_valid: bool,
}

impl VehicleState {
    pub const STREAM: &'static str = "est";
    pub const FIELDS: &'static str =
        "roll_deg,pitch_deg,yaw_deg,p_dps,q_dps,r_dps,alt_m,airspeed_mps,att_ok,alt_ok,air_ok,gps_ok";

    pub fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.f(self.roll * RAD_TO_DEG, 2)
            .f(self.pitch * RAD_TO_DEG, 2)
            .f(self.yaw * RAD_TO_DEG, 2);
        l.f(self.p * RAD_TO_DEG, 1)
            .f(self.q * RAD_TO_DEG, 1)
            .f(self.r * RAD_TO_DEG, 1);
        l.f(self.alt_m, 2).f(self.airspeed_mps, 2);
        l.b(self.attitude_valid)
            .b(self.altitude_valid)
            .b(self.airspeed_valid)
            .b(self.gps_valid);
        l
    }
}

/// Pilot sticks, normalized: roll/pitch/yaw -1..1, throttle 0..1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PilotInput {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub throttle: f32,
    /// Original microseconds, for RC passthrough channels.
    pub raw: [u16; 8],
    pub valid: bool,
}

/// Roll/pitch/yaw/throttle demand, normalized like [`PilotInput`]. The output of
/// a control law in a layered controller, the input of its mixer.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AxisCommand {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub throttle: f32,
}

/// Published by the control task for telemetry and logging.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ControlStatus {
    pub t: Instant,
    pub state: u8,
    pub armed: bool,
    /// Axis demand, if the active control has one (a layered one does).
    pub cmd: AxisCommand,
    pub loop_us: u32,
    pub missed: u32,
}

impl ControlStatus {
    pub const STREAM: &'static str = "ctrl";
    pub const FIELDS: &'static str =
        "state,armed,roll_cmd,pitch_cmd,yaw_cmd,thr_cmd,loop_us,missed";

    pub fn log(&self, state_name: &str) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.s(state_name)
            .b(self.armed)
            .f(self.cmd.roll, 3)
            .f(self.cmd.pitch, 3)
            .f(self.cmd.yaw, 3);
        l.f(self.cmd.throttle, 3).u(self.loop_us).u(self.missed);
        l
    }
}
