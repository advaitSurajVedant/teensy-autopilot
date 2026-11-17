//! Axis demand -> what each of the 12 channels does, by each channel's function
//! (`out1.func` ... `out12.func`): change the airframe without code.
//! Pulse widths and servo calibration are not done here: see `outputs`.

use super::layered::Mixer;
use super::{Actuator, Actuators, CHANNELS};
use crate::core::params::{ParamInfo, ParamKind, Params, LIVE};
use crate::messages::{AxisCommand, PilotInput};

pub mod function {
    pub const NONE: i32 = 0;
    pub const AILERON: i32 = 1;
    pub const ELEVATOR: i32 = 2;
    pub const THROTTLE: i32 = 3;
    pub const RUDDER: i32 = 4;
    pub const ELEVON_LEFT: i32 = 5;
    pub const ELEVON_RIGHT: i32 = 6;
    pub const VTAIL_LEFT: i32 = 7;
    pub const VTAIL_RIGHT: i32 = 8;
    /// 11..18: copy RC channel 1..8 as-is.
    pub const RC_PASSTHROUGH_1: i32 = 11;
    pub const RC_PASSTHROUGH_8: i32 = 18;
}

/// Function of each channel. V0 default: 1 aileron, 2 elevator, 3 throttle, 4 rudder.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceMixerConfig {
    pub function: [i32; CHANNELS],
}
impl Default for SurfaceMixerConfig {
    fn default() -> Self {
        use function::*;
        let mut function = [NONE; CHANNELS];
        function[..4].copy_from_slice(&[AILERON, ELEVATOR, THROTTLE, RUDDER]);
        Self { function }
    }
}

macro_rules! function_params {
    ($($n:literal),*) => {
        static FUNCTION_INFO: [ParamInfo; CHANNELS] = [$(
            ParamInfo { name: concat!("out", $n, ".func"), kind: ParamKind::Int, min: 0.0, max: 18.0, flags: LIVE,
                        help: "0 none 1 ail 2 ele 3 thr 4 rud 5/6 elevon 7/8 vtail 11-18 rc" },
        )*];
    };
}
function_params!(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12);

impl Params for SurfaceMixerConfig {
    fn count(&self) -> usize {
        CHANNELS
    }
    fn info(&self, i: usize) -> &'static ParamInfo {
        &FUNCTION_INFO[i]
    }
    fn get(&self, i: usize) -> f32 {
        self.function[i] as f32
    }
    fn store(&mut self, i: usize, value: f32) {
        self.function[i] = value as i32;
    }
}

/// Mixer for planes with ailerons/elevator/rudder, elevons or a V-tail.
#[derive(Default)]
pub struct SurfaceMixer;

/// What one channel does with the axis demand.
pub fn channel(function: i32, cmd: &AxisCommand, pilot: &PilotInput) -> Actuator {
    use function::*;
    let surface = |v: f32| Actuator::Centered(v.clamp(-1.0, 1.0));
    match function {
        AILERON => surface(cmd.roll),
        ELEVATOR => surface(cmd.pitch),
        RUDDER => surface(cmd.yaw),
        THROTTLE => Actuator::Range(cmd.throttle.clamp(0.0, 1.0)),
        ELEVON_LEFT => surface(cmd.pitch + cmd.roll),
        ELEVON_RIGHT => surface(cmd.pitch - cmd.roll),
        VTAIL_LEFT => surface(cmd.pitch + cmd.yaw),
        VTAIL_RIGHT => surface(cmd.pitch - cmd.yaw),
        f @ RC_PASSTHROUGH_1..=RC_PASSTHROUGH_8 => match pilot.raw[(f - RC_PASSTHROUGH_1) as usize]
        {
            0 => Actuator::Centered(0.0), // never received: hold trim
            us => Actuator::Pulse(us),
        },
        _ => Actuator::Off, // NONE or an unknown number: safest is no pulses
    }
}

impl Mixer for SurfaceMixer {
    type Config = SurfaceMixerConfig;

    fn mix(&self, cfg: &SurfaceMixerConfig, cmd: &AxisCommand, pilot: &PilotInput) -> Actuators {
        core::array::from_fn(|i| channel(cfg.function[i], cmd, pilot))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn functions() {
        let mut cfg = SurfaceMixerConfig::default();
        cfg.function[4] = function::ELEVON_LEFT;
        cfg.function[5] = function::RC_PASSTHROUGH_1 + 5;
        let cmd = AxisCommand {
            roll: 0.5,
            pitch: 1.0,
            yaw: -1.0,
            throttle: 0.25,
        };
        let mut pilot = PilotInput::default();
        pilot.raw[5] = 1777;
        let a = SurfaceMixer.mix(&cfg, &cmd, &pilot);
        assert_eq!(a[0], Actuator::Centered(0.5));
        assert_eq!(a[2], Actuator::Range(0.25));
        assert_eq!(a[4], Actuator::Centered(1.0)); // clamped
        assert_eq!(a[5], Actuator::Pulse(1777));
        assert_eq!(a[6], Actuator::Off);
    }

    #[test]
    fn param_names() {
        let cfg = SurfaceMixerConfig::default();
        assert_eq!(cfg.info(0).name, "out1.func");
        assert_eq!(cfg.info(11).name, "out12.func");
        assert!(crate::core::params::validate(&cfg).is_ok());
    }
}
