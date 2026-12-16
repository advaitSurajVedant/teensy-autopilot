//! Tests for the whole autopilot cycle (`Autopilot::step`), start to finish.
//! PC: `python tools/test.py app`. Teensy: `python tools/test.py app --board`
//! (on the Teensy, `hundred_cycles` also shows how long a cycle takes on the real CPU).
use super::*;
use crate::core::{Instant, Params};
use crate::estimation::SensorInputs;
use crate::messages::{BaroSample, RcSample};
use crate::modes::FlightState;
use crate::testkit::prelude::*;

crate::cases!("app":
    arms_flies_and_fails_safe,
    arm_switch_works_after_a_dropout,
    refuses_to_arm_without_airspeed,
    all_parameters_have_unique_short_names,
    hundred_cycles,
);

fn healthy_sensors() -> SensorInputs {
    SensorInputs {
        imu_ok: true,
        baro_ok: true,
        air_ok: true,
        baro_fresh: true,
        baro: BaroSample { t: Instant::ZERO, pressure_pa: 101_325.0, temp_c: 20.0 },
        ..Default::default()
    }
}

/// Throttle (ch 3) low, arm switch (ch 5) down, sticks centred.
fn rc_idle() -> RcSample {
    let mut rc = RcSample::default();
    rc.ch = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000];
    rc
}

fn step(ap: &mut Autopilot, cfg: &AutopilotConfig, sensors: SensorInputs, rc: RcSample, rc_t: u64, now: u64) -> Output {
    let input = Inputs { sensors, rc: Some(RcSample { t: ms(rc_t), ..rc }), ..Default::default() };
    ap.step(cfg, &input, ms(now))
}

fn arms_flies_and_fails_safe() -> TestResult {
    let cfg = AutopilotConfig::default();
    let mut ap = Autopilot::new();
    let mut rc = rc_idle();
    let mut t = 0;
    let mut out = Output::default();
    for _ in 0..3 {
        t += 10;
        out = step(&mut ap, &cfg, healthy_sensors(), rc, t, t);
    }
    ensure_eq!(ap.mode(), FlightState::Disarmed);
    ensure_eq!((out.pulses[2], out.pulses[0]), (1000, 1500)); // disarmed values

    rc.ch[4] = 2000; // arm switch up
    t += 10;
    step(&mut ap, &cfg, healthy_sensors(), rc, t, t);
    ensure_eq!(ap.mode(), FlightState::Manual);

    rc.ch[2] = 1500; // half throttle
    rc.ch[0] = 2000; // full right roll
    t += 10;
    let out = step(&mut ap, &cfg, healthy_sensors(), rc, t, t);
    ensure_eq!((out.pulses[2], out.pulses[0]), (1500, 2000));
    ensure_eq!(out.status.cmd.roll, 1.0);

    let rc_t = t;
    t += 1000; // no new RC for 1 s
    let out = step(&mut ap, &cfg, healthy_sensors(), rc, rc_t, t);
    ensure_eq!(ap.mode(), FlightState::Failsafe);
    ensure_eq!((out.pulses[2], out.pulses[0]), (1000, 1500)); // throttle cut, surfaces centred
    ensure!(out.changes.iter().any(|c| c.to == FlightState::Failsafe), "the change is reported");
    Ok(())
}

/// The switch goes down while RC is lost: the vehicle must not come back armed.
fn arm_switch_works_after_a_dropout() -> TestResult {
    let cfg = AutopilotConfig::default();
    let mut ap = Autopilot::new();
    let mut rc = rc_idle();
    step(&mut ap, &cfg, healthy_sensors(), rc, 10, 10);
    rc.ch[4] = 2000;
    step(&mut ap, &cfg, healthy_sensors(), rc, 20, 20);
    ensure_eq!(ap.mode(), FlightState::Manual);
    step(&mut ap, &cfg, healthy_sensors(), rc, 20, 1000);
    ensure_eq!(ap.mode(), FlightState::Failsafe);
    rc.ch[4] = 1000; // switch down, but the throttle stick was left up
    rc.ch[2] = 1600;
    let out = step(&mut ap, &cfg, healthy_sensors(), rc, 1010, 1010);
    ensure_eq!(ap.mode(), FlightState::Manual); // no disarm with the throttle up...
    ensure!(out.changes.iter().any(|c| !c.accepted), "...and the refusal is logged");
    rc.ch[2] = 1000;
    let out = step(&mut ap, &cfg, healthy_sensors(), rc, 1020, 1020);
    ensure_eq!(ap.mode(), FlightState::Disarmed);
    ensure_eq!((out.pulses[2], out.pulses[0]), (1000, 1500));
    Ok(())
}

fn refuses_to_arm_without_airspeed() -> TestResult {
    let cfg = AutopilotConfig::default();
    let mut ap = Autopilot::new();
    let sensors = SensorInputs { air_ok: false, ..healthy_sensors() };
    let mut rc = rc_idle();
    step(&mut ap, &cfg, sensors, rc, 10, 10);
    rc.ch[4] = 2000;
    step(&mut ap, &cfg, sensors, rc, 20, 20);
    ensure_eq!(ap.mode(), FlightState::Preflight); // sys.req_air is on by default
    Ok(())
}

fn all_parameters_have_unique_short_names() -> TestResult {
    let cfg = AutopilotConfig::default();
    ensure!(crate::core::params::validate(&cfg).is_ok());
    ensure!(cfg.count() > 90, "{} parameters", cfg.count());
    ensure_eq!(cfg.get(some!(cfg.index_of("out3.disarm"))), 1000.0);
    ensure_eq!(cfg.get(some!(cfg.index_of("out3.func"))), 3.0);
    ensure_eq!(cfg.get(some!(cfg.index_of("stab.roll_kp"))), 0.8);
    Ok(())
}

/// 100 full cycles in Stabilize. On the Teensy, this test's run time / 100 is
/// what one control loop costs.
fn hundred_cycles() -> TestResult {
    let cfg = AutopilotConfig::default();
    let mut ap = Autopilot::new();
    let mut rc = rc_idle();
    step(&mut ap, &cfg, healthy_sensors(), rc, 10, 10);
    rc.ch[4] = 2000;
    step(&mut ap, &cfg, healthy_sensors(), rc, 20, 20);
    rc.ch[5] = 2000; // mode switch: stabilize
    for i in 0..100u64 {
        let t = 30 + i * 10;
        let mut sensors = healthy_sensors();
        sensors.imu.qw = 1.0;
        step(&mut ap, &cfg, sensors, rc, t, t);
    }
    ensure!(ap.mode() == FlightState::Stabilize || ap.mode() == FlightState::Manual);
    Ok(())
}
