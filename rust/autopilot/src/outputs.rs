//! Actuator demands -> servo/ESC pulse widths (µs), per channel calibration:
//! `outN.min`, `outN.trim`, `outN.max`, `outN.rev`, and `outN.disarm` (the pulse
//! held while not armed; 0 = no pulses). This depends on the servos, not on the
//! control algorithm, so it stays the same whatever `Control` is used.

use crate::control::{Actuator, Actuators, CHANNELS};
use crate::core::params::{ParamInfo, ParamKind, Params, LIVE};

#[derive(Clone, Copy, Debug)]
pub struct ChannelCalibration {
    pub min_us: i32,
    pub trim_us: i32,
    pub max_us: i32,
    pub reverse: i32,
    /// 0 = no pulses while disarmed.
    pub disarmed_us: i32,
}
impl Default for ChannelCalibration {
    fn default() -> Self {
        Self {
            min_us: 1000,
            trim_us: 1500,
            max_us: 2000,
            reverse: 0,
            disarmed_us: 0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct OutputsConfig {
    pub ch: [ChannelCalibration; CHANNELS],
}
impl Default for OutputsConfig {
    /// V0: surfaces on 1, 2, 4 centred and throttle on 3 at minimum while disarmed.
    fn default() -> Self {
        let mut ch = [ChannelCalibration::default(); CHANNELS];
        for (i, disarmed) in [(0, 1500), (1, 1500), (2, 1000), (3, 1500)] {
            ch[i].disarmed_us = disarmed;
        }
        Self { ch }
    }
}

const PER_CHANNEL: usize = 5;

macro_rules! calibration_params {
    ($($n:literal),*) => {
        static INFO: [ParamInfo; CHANNELS * PER_CHANNEL] = [$(
            ParamInfo { name: concat!("out", $n, ".min"), kind: ParamKind::Int, min: 800.0, max: 2200.0, flags: LIVE, help: "pulse at -1 / 0 throttle, us" },
            ParamInfo { name: concat!("out", $n, ".trim"), kind: ParamKind::Int, min: 800.0, max: 2200.0, flags: LIVE, help: "pulse at centre, us" },
            ParamInfo { name: concat!("out", $n, ".max"), kind: ParamKind::Int, min: 800.0, max: 2200.0, flags: LIVE, help: "pulse at +1 / full throttle, us" },
            ParamInfo { name: concat!("out", $n, ".rev"), kind: ParamKind::Int, min: 0.0, max: 1.0, flags: LIVE, help: "1 = reversed" },
            ParamInfo { name: concat!("out", $n, ".disarm"), kind: ParamKind::Int, min: 0.0, max: 2200.0, flags: LIVE, help: "pulse while disarmed, 0 = none" },
        )*];
    };
}
calibration_params!(1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12);

impl Params for OutputsConfig {
    fn count(&self) -> usize {
        CHANNELS * PER_CHANNEL
    }
    fn info(&self, i: usize) -> &'static ParamInfo {
        &INFO[i]
    }
    fn get(&self, i: usize) -> f32 {
        let c = &self.ch[i / PER_CHANNEL];
        [c.min_us, c.trim_us, c.max_us, c.reverse, c.disarmed_us][i % PER_CHANNEL] as f32
    }
    fn store(&mut self, i: usize, value: f32) {
        let c = &mut self.ch[i / PER_CHANNEL];
        let v = value as i32;
        match i % PER_CHANNEL {
            0 => c.min_us = v,
            1 => c.trim_us = v,
            2 => c.max_us = v,
            3 => c.reverse = v,
            _ => c.disarmed_us = v,
        }
    }
}

/// Pulse width for one channel; 0 = no pulses.
pub fn pulse(a: Actuator, c: &ChannelCalibration, armed: bool) -> u16 {
    if a == Actuator::Off {
        return 0;
    }
    if !armed {
        return c.disarmed_us.max(0) as u16;
    }
    let us = match a {
        Actuator::Off => 0.0,
        Actuator::Centered(v) => {
            // -1..1, asymmetric around trim so min/trim/max are hit exactly
            let v = if c.reverse != 0 { -v } else { v }.clamp(-1.0, 1.0);
            let span = if v >= 0.0 {
                c.max_us - c.trim_us
            } else {
                c.trim_us - c.min_us
            };
            c.trim_us as f32 + v * span as f32
        }
        Actuator::Range(v) => {
            let v = if c.reverse != 0 { 1.0 - v } else { v }.clamp(0.0, 1.0);
            c.min_us as f32 + v * (c.max_us - c.min_us) as f32
        }
        Actuator::Pulse(us) => (us as i32).clamp(c.min_us, c.max_us) as f32,
    };
    (us + 0.5) as u16
}

pub fn pulses(cfg: &OutputsConfig, actuators: &Actuators, armed: bool) -> [u16; CHANNELS] {
    core::array::from_fn(|i| pulse(actuators[i], &cfg.ch[i], armed))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibration_reverse_and_disarmed() {
        let mut cfg = OutputsConfig::default();
        cfg.ch[1].reverse = 1;
        let mut a: Actuators = [Actuator::Off; CHANNELS];
        a[0] = Actuator::Centered(0.5);
        a[1] = Actuator::Centered(1.0);
        a[2] = Actuator::Range(0.25);
        a[3] = Actuator::Centered(-1.0);
        a[4] = Actuator::Pulse(2100);
        let p = pulses(&cfg, &a, true);
        assert_eq!(&p[..6], &[1750, 1000, 1250, 1000, 2000, 0]);
        let p = pulses(&cfg, &a, false);
        assert_eq!((p[0], p[2], p[4], p[5]), (1500, 1000, 0, 0));
    }

    #[test]
    fn param_names() {
        let cfg = OutputsConfig::default();
        assert_eq!(cfg.info(0).name, "out1.min");
        assert_eq!(cfg.info(59).name, "out12.disarm");
        assert!(crate::core::params::validate(&cfg).is_ok());
    }
}
