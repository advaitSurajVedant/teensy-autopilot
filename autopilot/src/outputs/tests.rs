//! Tests for the outputs stage (servo calibration). PC: `python tools/test.py outputs`.
//! Teensy: `python tools/test.py outputs --board`.
use super::*;
use crate::core::Params;
use crate::testkit::prelude::*;

crate::cases!("outputs": calibration_reverse_and_disarmed, param_names);

fn calibration_reverse_and_disarmed() -> TestResult {
    let mut cfg = OutputsConfig::default();
    cfg.ch[1].reverse = 1;
    let mut a: Actuators = [Actuator::Off; CHANNELS];
    a[0] = Actuator::Centered(0.5);
    a[1] = Actuator::Centered(1.0); // reversed
    a[2] = Actuator::Range(0.25);
    a[3] = Actuator::Centered(-1.0);
    a[4] = Actuator::Pulse(2100); // kept within max
    let p = pulses(&cfg, &a, true);
    ensure_eq!(&p[..6], &[1750, 1000, 1250, 1000, 2000, 0]);
    let p = pulses(&cfg, &a, false);
    ensure_eq!((p[0], p[2], p[4], p[5]), (1500, 1000, 0, 0));
    Ok(())
}

fn param_names() -> TestResult {
    let cfg = OutputsConfig::default();
    ensure_eq!(cfg.info(0).name, "out1.min");
    ensure_eq!(cfg.info(59).name, "out12.disarm");
    ensure!(crate::core::params::validate(&cfg).is_ok());
    Ok(())
}
