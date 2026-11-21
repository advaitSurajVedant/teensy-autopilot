//! Tests for the PID controller. PC: `python tools/test.py pid`. Teensy: `python tools/test.py pid --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("control/pid": p_i_d_terms, integral_and_output_are_clamped, reset_clears_the_integral);

fn gains() -> PidGains {
    PidGains { kp: 2.0, ki: 1.0, kd: 0.5, i_limit: 0.1, out_limit: 1.0 }
}

fn p_i_d_terms() -> TestResult {
    let mut pid = Pid::default();
    // P: 2 * 0.1, I: 1 * 0.1 * 0.01
    ensure_near!(pid.update(&gains(), 0.1, 0.0, 0.01), 0.201, 1e-6);
    // D acts on the measured rate (1 rad/s): -0.5, plus the integral kept from before.
    ensure_near!(pid.update(&gains(), 0.0, 1.0, 0.01), 0.001 - 0.5, 1e-6);
    Ok(())
}

fn integral_and_output_are_clamped() -> TestResult {
    let mut pid = Pid::default();
    for _ in 0..1000 {
        pid.update(&gains(), 1.0, 0.0, 0.01);
    }
    ensure_near!(pid.integral(), 0.1, 1e-6);
    ensure_near!(pid.update(&gains(), 5.0, 0.0, 0.01), 1.0, 1e-6);
    Ok(())
}

fn reset_clears_the_integral() -> TestResult {
    let mut pid = Pid::default();
    for _ in 0..10 {
        pid.update(&gains(), 1.0, 0.0, 0.01);
    }
    ensure!(pid.integral() > 0.0);
    pid.reset();
    ensure_eq!(pid.integral(), 0.0);
    Ok(())
}
