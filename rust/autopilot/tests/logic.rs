//! State machine, params, console, telemetry and the whole pipeline
//! (mirrors the C++ test_logic.cpp).
mod common;

use autopilot::app::{Autopilot, AutopilotConfig, Inputs};
use autopilot::control::{Actuator, Actuators, Control, ControlMode, CHANNELS};
use autopilot::core::params::{self, Params, RESTART};
use autopilot::core::{Duration, Health, Instant, LogOutput};
use autopilot::drivers::radio::{mavlink, Radio, RadioConfig};
use autopilot::estimation::SensorInputs;
use autopilot::messages::{AxisCommand, BaroSample, PilotInput, RcSample, VehicleState};
use autopilot::modes::{
    rules, Conditions, Event, EventDetector, FlightState, RcMapConfig, StateMachine, Transition,
};
use autopilot::services::console::{Console, Context, FirmwareInfo, Outcome};
use autopilot::services::health_report::HealthReporter;
use autopilot::services::telemetry::{Telemetry, TelemetryConfig};
use common::*;

fn ms(v: u64) -> Instant {
    Instant::from_ms(v)
}

fn ready() -> Conditions {
    Conditions {
        sensors_ready: true,
        attitude_ok: true,
        rc_ok: true,
        throttle_low: true,
    }
}

#[test]
fn state_machine_normal_sequence() {
    let mut m = StateMachine::default();
    let c = ready();
    assert!(m.dispatch(Event::BootDone, &c));
    assert!(m.dispatch(Event::SensorsReady, &c));
    assert_eq!(m.state(), FlightState::Disarmed);
    assert!(m.dispatch(Event::ArmRequest, &c));
    assert!(m.info().armed);
    assert_eq!(m.info().control, ControlMode::Manual);
    assert!(m.dispatch(Event::SelectStabilize, &c));
    assert!(!m.dispatch(Event::SelectStabilize, &c));
    assert!(m.dispatch(Event::RcLost, &c));
    assert_eq!(m.state(), FlightState::Failsafe);
    assert!(m.dispatch(Event::RcRestored, &c));
    assert!(m.dispatch(Event::DisarmRequest, &c));
    assert_eq!(m.state(), FlightState::Disarmed);
}

#[test]
fn state_machine_guards() {
    let mut m = StateMachine::default();
    let mut c = ready();
    m.dispatch(Event::BootDone, &c);
    m.dispatch(Event::SensorsReady, &c);
    c.throttle_low = false;
    assert!(!m.dispatch(Event::ArmRequest, &c));
    assert!(m.last_rejected());
    let c = ready();
    m.dispatch(Event::ArmRequest, &c);
    let no_att = Conditions {
        attitude_ok: false,
        ..c
    };
    assert!(!m.dispatch(Event::SelectStabilize, &no_att));
    let thr_high = Conditions {
        throttle_low: false,
        ..c
    };
    assert!(!m.dispatch(Event::DisarmRequest, &thr_high));
    assert!(rules::TRANSITIONS.len() > 10);
}

#[test]
fn state_machine_custom_table() {
    static TABLE: &[Transition] = &[
        Transition {
            from: Some(FlightState::Boot),
            event: Event::BootDone,
            guard: None,
            to: FlightState::Disarmed,
        },
        Transition {
            from: None,
            event: Event::RcLost,
            guard: None,
            to: FlightState::Failsafe,
        },
    ];
    let mut m = StateMachine::new(TABLE);
    let c = Conditions::default();
    m.dispatch(Event::BootDone, &c);
    assert!(m.dispatch(Event::RcLost, &c));
    assert_eq!(m.state(), FlightState::Failsafe);
}

#[test]
fn arm_switch_must_be_toggled() {
    let cfg = RcMapConfig::default();
    let mut d = EventDetector::default();
    let mut rc = RcSample::default();
    rc.ch[2] = 1000;
    rc.ch[4] = 2000; // switch already up
    let (_, e) = d.detect(&cfg, Some(&rc), ms(0), true, true, &[]);
    assert!(e.contains(&Event::BootDone) && !e.contains(&Event::ArmRequest));
    let (_, e) = d.detect(&cfg, Some(&rc), ms(0), true, true, &[]);
    assert!(!e.contains(&Event::ArmRequest));
    rc.ch[4] = 1000;
    d.detect(&cfg, Some(&rc), ms(0), true, true, &[]);
    rc.ch[4] = 2000;
    let (_, e) = d.detect(&cfg, Some(&rc), ms(0), true, true, &[]);
    assert!(e.contains(&Event::ArmRequest));
    // RC older than rc.timeout_ms (500)
    let (c, e) = d.detect(&cfg, Some(&rc), ms(600), true, true, &[]);
    assert!(e.contains(&Event::RcLost) && !c.rc_ok);
    // requests from the console come through as events
    let (_, e) = d.detect(&cfg, None, ms(700), true, true, &[Event::DisarmRequest]);
    assert!(e.contains(&Event::DisarmRequest));
}

fn healthy_sensors() -> SensorInputs {
    SensorInputs {
        imu_ok: true,
        baro_ok: true,
        air_ok: true,
        baro_fresh: true,
        baro: BaroSample {
            t: Instant::ZERO,
            pressure_pa: 101_325.0,
            temp_c: 20.0,
        },
        ..Default::default()
    }
}

#[test]
fn autopilot_arms_flies_and_failsafes() {
    let cfg = AutopilotConfig::default();
    let mut ap = Autopilot::new();
    let mut input = Inputs {
        sensors: healthy_sensors(),
        ..Default::default()
    };
    let mut rc = RcSample::default();
    rc.ch[2] = 1000;
    rc.ch[4] = 1000;
    let mut t = 0;
    let step = |ap: &mut Autopilot, input: &mut Inputs, rc: RcSample, rc_t: u64, now: u64| {
        input.rc = Some(RcSample { t: ms(rc_t), ..rc });
        ap.step(&cfg, input, ms(now))
    };
    let mut out = Default::default();
    for _ in 0..3 {
        t += 10;
        out = step(&mut ap, &mut input, rc, t, t);
    }
    assert_eq!(ap.mode(), FlightState::Disarmed);
    assert_eq!((out.pulses[2], out.pulses[0]), (1000, 1500));
    rc.ch[4] = 2000;
    t += 10;
    step(&mut ap, &mut input, rc, t, t);
    assert_eq!(ap.mode(), FlightState::Manual);
    rc.ch[2] = 1500;
    rc.ch[0] = 2000;
    t += 10;
    let out = step(&mut ap, &mut input, rc, t, t);
    assert_eq!((out.pulses[2], out.pulses[0]), (1500, 2000));
    assert_eq!(out.status.cmd.roll, 1.0); // the layered control reports its axis demand
    let rc_t = t;
    t += 1000; // no new RC for 1 s
    let out = step(&mut ap, &mut input, rc, rc_t, t);
    assert_eq!(ap.mode(), FlightState::Failsafe);
    assert_eq!((out.pulses[2], out.pulses[0]), (1000, 1500));
    assert!(out.changes.iter().any(|c| c.to == FlightState::Failsafe));
}

#[test]
fn autopilot_refuses_arm_without_airspeed() {
    let cfg = AutopilotConfig::default();
    let mut ap = Autopilot::new();
    let mut input = Inputs {
        sensors: SensorInputs {
            air_ok: false,
            ..healthy_sensors()
        },
        ..Default::default()
    };
    let mut rc = RcSample::default();
    rc.ch[2] = 1000;
    rc.ch[4] = 1000;
    input.rc = Some(RcSample { t: ms(10), ..rc });
    ap.step(&cfg, &input, ms(10));
    rc.ch[4] = 2000;
    input.rc = Some(RcSample { t: ms(20), ..rc });
    ap.step(&cfg, &input, ms(20));
    assert_eq!(ap.mode(), FlightState::Preflight);
}

/// A made-up single-layer control (no separate mixer), to show that anything
/// implementing `Control` plugs into the same place.
#[derive(Default)]
struct DirectControl;

#[derive(Clone, Copy, Debug, Default)]
struct DirectConfig {
    gain: f32,
}
autopilot::impl_params!(DirectConfig { gain: Float "dir.gain" [0, 10] LIVE "gain" });

impl Control for DirectControl {
    type Config = DirectConfig;
    fn update(
        &mut self,
        cfg: &DirectConfig,
        mode: ControlMode,
        state: &VehicleState,
        pilot: &PilotInput,
        _dt: Duration,
    ) -> Actuators {
        let mut a = [Actuator::Off; CHANNELS];
        if mode != ControlMode::Off {
            a[0] = Actuator::Centered(pilot.roll - cfg.gain * state.roll);
            a[1] = Actuator::Range(pilot.throttle);
        }
        a
    }
}

#[test]
fn control_is_one_interface_layered_or_not() {
    let pilot = PilotInput {
        roll: 0.5,
        throttle: 0.3,
        valid: true,
        ..Default::default()
    };
    let state = VehicleState::default();
    let dt = Duration::from_ms(10);

    // Two layers: law + mixer.
    let mut layered = autopilot::app::FlightControl::default();
    let cfg = Default::default();
    let a = layered.update(&cfg, ControlMode::Manual, &state, &pilot, dt);
    assert_eq!(
        (a[0], a[2]),
        (Actuator::Centered(0.5), Actuator::Range(0.3))
    );
    assert_eq!(
        layered.axis_command(),
        Some(AxisCommand {
            roll: 0.5,
            throttle: 0.3,
            ..Default::default()
        })
    );

    // One combined algorithm.
    let mut direct = DirectControl;
    let a = direct.update(
        &DirectConfig { gain: 1.0 },
        ControlMode::Manual,
        &state,
        &pilot,
        dt,
    );
    assert_eq!(
        (a[0], a[1]),
        (Actuator::Centered(0.5), Actuator::Range(0.3))
    );
    assert_eq!(direct.axis_command(), None);
}

#[test]
fn all_autopilot_parameters_have_unique_short_names() {
    let cfg = AutopilotConfig::default();
    params::validate(&cfg).unwrap();
    assert!(cfg.count() > 90);
    assert_eq!(cfg.get(cfg.index_of("out3.disarm").unwrap()), 1000.0);
    assert_eq!(cfg.get(cfg.index_of("out3.func").unwrap()), 3.0);
    assert_eq!(cfg.get(cfg.index_of("stab.roll_kp").unwrap()), 0.8);
}

#[test]
fn console_set_is_recorded() {
    #[derive(Default)]
    struct P {
        osr: i32,
    }
    autopilot::impl_params!(P { osr: Int "baro.osr" [256, 4096] RESTART "osr" });
    let _ = RESTART;
    let mut p = P { osr: 4096 };
    let mut console = Console::new(FirmwareInfo {
        name: "test",
        language: "rust",
        version: "1",
    });
    let mut log = CaptureLog::default();
    let devices = [("baro", Health::default())];
    let mut ctx = Context {
        params: &mut p,
        devices: &devices,
        schemas: &[("baro", "pressure_pa,temp_c")],
        help: &[],
    };
    let mut line = None;
    for b in b"set baro.osr 1024\n" {
        if let Some(l) = console.feed(*b) {
            line = Some(l);
        }
    }
    let line = line.unwrap();
    assert!(matches!(
        console.execute(&line, Instant::from_us(500), &mut ctx, &mut log),
        Outcome::Done
    ));
    assert!(log.contains("#cmd,500,set baro.osr 1024"));
    assert!(log.contains("#param_set,500,baro.osr,1024"));
    assert!(log.contains("restart"));
    console.execute("set baro.osr 3", Instant::from_us(600), &mut ctx, &mut log);
    assert!(log.contains("#error,set baro.osr: out of range"));
    assert!(matches!(
        console.execute("restart baro", Instant::from_us(700), &mut ctx, &mut log),
        Outcome::Restart("baro")
    ));
    assert!(matches!(
        console.execute("frob 1", Instant::from_us(800), &mut ctx, &mut log),
        Outcome::Command(_)
    ));
    console.execute("schema", Instant::from_us(900), &mut ctx, &mut log);
    assert!(log.contains("#schema,baro,t_us,pressure_pa,temp_c"));
    drop(ctx);
    assert_eq!(p.osr, 1024);
}

#[test]
fn telemetry_param_set_over_mavlink() {
    let mut uart = FakeUart::new();
    let mut radio = Radio::new();
    radio.configure(&RadioConfig::default());
    radio.begin(&mut uart, ms(0));
    let mut cfg = AutopilotConfig::default();
    let mut tel = Telemetry::default();
    let w = mavlink::param_set(1, 1, "stab.roll_kp", 1.5, mavlink::MAV_PARAM_TYPE_REAL32);
    let mut frame = [0u8; mavlink::MAX_FRAME];
    let n = mavlink::encode(
        0,
        255,
        190,
        mavlink::id::PARAM_SET,
        w.as_slice(),
        &mut frame,
    );
    uart.feed(&frame[..n]);
    let mut budget = 0;
    while let Some(f) = radio.poll(&mut uart, ms(0), &mut budget) {
        tel.on_frame(&f, &mut radio, &mut uart, &mut cfg);
    }
    assert_eq!(cfg.control.law.roll_kp, 1.5);
    let mut p = mavlink::Parser::default();
    let reply = uart
        .tx
        .iter()
        .filter_map(|&b| p.feed(b))
        .find(|f| f.msgid == mavlink::id::PARAM_VALUE)
        .expect("PARAM_VALUE");
    let (value, name) = mavlink::decode_param_value(&reply.payload);
    assert_eq!((value, name.as_str()), (1.5, "stab.roll_kp"));
    // and telemetry goes out
    uart.tx.clear();
    tel.tick(
        ms(0),
        &TelemetryConfig::default(),
        &mut radio,
        &mut uart,
        &cfg,
        &Default::default(),
        &Default::default(),
        0,
    );
    let mut p = mavlink::Parser::default();
    assert!(uart
        .tx
        .iter()
        .filter_map(|&b| p.feed(b))
        .any(|f| f.msgid == mavlink::id::HEARTBEAT));
}

#[test]
fn health_report_rate() {
    let mut h = Health::default();
    let mut rep = HealthReporter::default();
    let mut log = CaptureLog::default();
    rep.report(&[("baro", h)], ms(1000), &mut log);
    for t in (1001..=2000).step_by(10) {
        h.sample_ok(ms(t));
    }
    rep.report(&[("baro", h)], ms(2000), &mut log);
    assert!(
        log.contains("health,2000000,baro,ok,100,0,100.0"),
        "{}",
        log.0
    );
    log.write_str("");
}
