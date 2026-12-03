//! Tests for the surface mixer. PC: `python tools/test.py mixer`. Teensy: `python tools/test.py mixer --board`.
use super::*;
use crate::core::Params;
use crate::testkit::prelude::*;

crate::cases!("control/mixer": channel_functions, param_names);

fn channel_functions() -> TestResult {
    let mut cfg = SurfaceMixerConfig::default();
    cfg.function[4] = function::ELEVON_LEFT;
    cfg.function[5] = function::RC_PASSTHROUGH_1 + 5;
    let cmd = AxisCommand { roll: 0.5, pitch: 1.0, yaw: -1.0, throttle: 0.25 };
    let mut pilot = PilotInput::default();
    pilot.raw[5] = 1777;
    let a = SurfaceMixer.mix(&cfg, &cmd, &pilot);
    ensure_eq!(a[0], Actuator::Centered(0.5)); // aileron
    ensure_eq!(a[2], Actuator::Range(0.25)); // throttle
    ensure_eq!(a[4], Actuator::Centered(1.0)); // elevon, clamped
    ensure_eq!(a[5], Actuator::Pulse(1777)); // RC passthrough
    ensure_eq!(a[6], Actuator::Off); // unused
    Ok(())
}

fn param_names() -> TestResult {
    let cfg = SurfaceMixerConfig::default();
    ensure_eq!(cfg.info(0).name, "out1.func");
    ensure_eq!(cfg.info(11).name, "out12.func");
    ensure!(crate::core::params::validate(&cfg).is_ok());
    Ok(())
}
