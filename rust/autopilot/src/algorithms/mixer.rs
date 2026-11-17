//! Controller outputs -> 12 actuator channels. Each channel has a function
//! (what it drives), min/trim/max, reverse and its disarmed pulse, all
//! parameters (`out1.func`, `out1.min`, ...): change the airframe without code.

use crate::core::params::{ParamInfo, Params};
use crate::messages::{ControlOutput, PilotInput};

pub const CHANNELS: usize = 12;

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

#[derive(Clone, Copy, Debug)]
pub struct OutputChannelConfig {
    pub function: i32,
    pub min_us: i32,
    pub trim_us: i32,
    pub max_us: i32,
    pub reverse: i32,
    /// 0 = no pulses while disarmed.
    pub disarmed_us: i32,
}
impl Default for OutputChannelConfig {
    fn default() -> Self {
        Self {
            function: 0,
            min_us: 1000,
            trim_us: 1500,
            max_us: 2000,
            reverse: 0,
            disarmed_us: 0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct MixerConfig {
    pub ch: [OutputChannelConfig; CHANNELS],
}
impl Default for MixerConfig {
    /// V0 defaults: 1 aileron, 2 elevator, 3 throttle, 4 rudder.
    fn default() -> Self {
        let mut ch = [OutputChannelConfig::default(); CHANNELS];
        ch[0] = OutputChannelConfig {
            function: function::AILERON,
            disarmed_us: 1500,
            ..Default::default()
        };
        ch[1] = OutputChannelConfig {
            function: function::ELEVATOR,
            disarmed_us: 1500,
            ..Default::default()
        };
        ch[2] = OutputChannelConfig {
            function: function::THROTTLE,
            disarmed_us: 1000,
            ..Default::default()
        };
        ch[3] = OutputChannelConfig {
            function: function::RUDDER,
            disarmed_us: 1500,
            ..Default::default()
        };
        Self { ch }
    }
}

macro_rules! channel_param_info {
    ($($n:literal),*) => {
        static CHANNEL_INFO: &[ParamInfo] = &[$(
            ParamInfo { name: concat!("out", $n, ".func"), kind: crate::core::params::ParamKind::Int, min: 0.0, max: 18.0, flags: 0, help: "actuator channel" },
            ParamInfo { name: concat!("out", $n, ".min"), kind: crate::core::params::ParamKind::Int, min: 800.0, max: 2200.0, flags: 0, help: "actuator channel" },
            ParamInfo { name: concat!("out", $n, ".trim"), kind: crate::core::params::ParamKind::Int, min: 800.0, max: 2200.0, flags: 0, help: "actuator channel" },
            ParamInfo { name: concat!("out", $n, ".max"), kind: crate::core::params::ParamKind::Int, min: 800.0, max: 2200.0, flags: 0, help: "actuator channel" },
            ParamInfo { name: concat!("out", $n, ".rev"), kind: crate::core::params::ParamKind::Int, min: 0.0, max: 1.0, flags: 0, help: "actuator channel" },
            ParamInfo { name: concat!("out", $n, ".disarm"), kind: crate::core::params::ParamKind::Int, min: 0.0, max: 2200.0, flags: 0, help: "actuator channel" },
        )*];
    };
}
channel_param_info!(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12);

impl Params for MixerConfig {
    fn count(&self) -> usize {
        CHANNELS * 6
    }
    fn info(&self, index: usize) -> &'static ParamInfo {
        &CHANNEL_INFO[index]
    }
    fn get(&self, index: usize) -> f32 {
        let c = &self.ch[index / 6];
        [
            c.function,
            c.min_us,
            c.trim_us,
            c.max_us,
            c.reverse,
            c.disarmed_us,
        ][index % 6] as f32
    }
    fn store(&mut self, index: usize, value: f32) {
        let c = &mut self.ch[index / 6];
        let v = value as i32;
        match index % 6 {
            0 => c.function = v,
            1 => c.min_us = v,
            2 => c.trim_us = v,
            3 => c.max_us = v,
            4 => c.reverse = v,
            _ => c.disarmed_us = v,
        }
    }
}

/// -1..1 -> pulse, asymmetric around trim so min/trim/max are hit exactly.
fn to_pulse(v: f32, c: &OutputChannelConfig) -> u16 {
    let mut v = v.clamp(-1.0, 1.0);
    if c.reverse != 0 {
        v = -v;
    }
    let us = if v >= 0.0 {
        c.trim_us as f32 + v * (c.max_us - c.trim_us) as f32
    } else {
        c.trim_us as f32 + v * (c.trim_us - c.min_us) as f32
    };
    (us + 0.5) as u16
}

/// Pulse for one channel; 0 = no pulses.
pub fn channel_pulse(
    c: &OutputChannelConfig,
    out: &ControlOutput,
    pilot: &PilotInput,
    armed: bool,
) -> u16 {
    use function::*;
    if c.function == NONE {
        return 0;
    }
    if !armed {
        return c.disarmed_us as u16;
    }
    match c.function {
        AILERON => to_pulse(out.roll, c),
        ELEVATOR => to_pulse(out.pitch, c),
        RUDDER => to_pulse(out.yaw, c),
        THROTTLE => {
            (c.min_us as f32 + out.throttle.clamp(0.0, 1.0) * (c.max_us - c.min_us) as f32 + 0.5)
                as u16
        }
        ELEVON_LEFT => to_pulse(out.pitch + out.roll, c),
        ELEVON_RIGHT => to_pulse(out.pitch - out.roll, c),
        VTAIL_LEFT => to_pulse(out.pitch + out.yaw, c),
        VTAIL_RIGHT => to_pulse(out.pitch - out.yaw, c),
        f @ RC_PASSTHROUGH_1..=RC_PASSTHROUGH_8 => {
            let us = pilot.raw[(f - RC_PASSTHROUGH_1) as usize];
            if us == 0 {
                c.trim_us as u16
            } else {
                (us as i32).clamp(c.min_us, c.max_us) as u16
            }
        }
        _ => 0, // unknown function number: safest is no pulses
    }
}

pub fn mix(
    config: &MixerConfig,
    out: &ControlOutput,
    pilot: &PilotInput,
    armed: bool,
) -> [u16; CHANNELS] {
    core::array::from_fn(|i| channel_pulse(&config.ch[i], out, pilot, armed))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn functions_reverse_and_disarmed() {
        let mut cfg = MixerConfig::default();
        cfg.ch[1].reverse = 1;
        cfg.ch[4].function = function::ELEVON_LEFT;
        cfg.ch[5].function = function::RC_PASSTHROUGH_1 + 5;
        let out = ControlOutput {
            roll: 0.5,
            pitch: 1.0,
            yaw: -1.0,
            throttle: 0.25,
        };
        let mut pilot = PilotInput::default();
        pilot.raw[5] = 1777;
        let p = mix(&cfg, &out, &pilot, true);
        assert_eq!(&p[..7], &[1750, 1000, 1250, 1000, 2000, 1777, 0]);
        let p = mix(&cfg, &out, &pilot, false);
        assert_eq!((p[0], p[2], p[4]), (1500, 1000, 0));
    }

    #[test]
    fn param_names() {
        let cfg = MixerConfig::default();
        assert_eq!(cfg.info(0).name, "out1.func");
        assert_eq!(cfg.info(71).name, "out12.disarm");
        assert!(crate::core::params::validate(&cfg).is_ok());
    }
}
