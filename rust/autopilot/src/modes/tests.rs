//! Tests for flight modes: the rule table, the state machine and the RC events.
//! PC: `python tools/test.py modes`. Teensy: `python tools/test.py modes --board`.
use super::*;
use crate::messages::RcSample;
use crate::testkit::prelude::*;

crate::cases!("modes":
    normal_sequence,
    guards_block_unsafe_transitions,
    custom_table,
    every_state_has_a_row_in_states,
    arm_switch_must_be_toggled,
    arm_switch_down_disarms_after_a_dropout,
    refused_disarm_is_sent_again_at_low_throttle,
);

fn ready() -> Conditions {
    Conditions {
        sensors_ready: true,
        attitude_ok: true,
        rc_ok: true,
        throttle_low: true,
    }
}

fn normal_sequence() -> TestResult {
    let mut m = StateMachine::default();
    let c = ready();
    ensure!(m.dispatch(Event::BootDone, &c));
    ensure!(m.dispatch(Event::SensorsReady, &c));
    ensure_eq!(m.state(), FlightState::Disarmed);
    ensure!(m.dispatch(Event::ArmRequest, &c));
    ensure!(m.info().armed);
    ensure_eq!(m.info().control, ControlMode::Manual);
    ensure!(m.dispatch(Event::SelectStabilize, &c));
    ensure!(!m.dispatch(Event::SelectStabilize, &c), "already in stabilize");
    ensure!(m.dispatch(Event::RcLost, &c));
    ensure_eq!(m.state(), FlightState::Failsafe);
    ensure!(m.dispatch(Event::RcRestored, &c));
    ensure!(m.dispatch(Event::DisarmRequest, &c));
    ensure_eq!(m.state(), FlightState::Disarmed);
    Ok(())
}

fn guards_block_unsafe_transitions() -> TestResult {
    let mut m = StateMachine::default();
    let c = ready();
    m.dispatch(Event::BootDone, &c);
    m.dispatch(Event::SensorsReady, &c);
    let throttle_up = Conditions { throttle_low: false, ..c };
    ensure!(!m.dispatch(Event::ArmRequest, &throttle_up), "no arming with throttle up");
    ensure!(m.last_rejected());
    m.dispatch(Event::ArmRequest, &c);
    let no_attitude = Conditions { attitude_ok: false, ..c };
    ensure!(!m.dispatch(Event::SelectStabilize, &no_attitude), "no stabilize without attitude");
    ensure!(!m.dispatch(Event::DisarmRequest, &throttle_up), "no disarm with throttle up");
    Ok(())
}

fn custom_table() -> TestResult {
    static TABLE: &[Transition] = &[
        Transition { from: Some(FlightState::Boot), event: Event::BootDone, guard: None, to: FlightState::Disarmed },
        Transition { from: None, event: Event::RcLost, guard: None, to: FlightState::Failsafe },
    ];
    let mut m = StateMachine::new(TABLE);
    let c = Conditions::default();
    m.dispatch(Event::BootDone, &c);
    ensure!(m.dispatch(Event::RcLost, &c), "`from: None` matches any state");
    ensure_eq!(m.state(), FlightState::Failsafe);
    Ok(())
}

fn every_state_has_a_row_in_states() -> TestResult {
    for row in rules::TRANSITIONS {
        for s in [row.from.unwrap_or(row.to), row.to] {
            ensure!(rules::STATES.iter().any(|i| i.state == s), "{:?} has no STATES row", s);
        }
    }
    for info in rules::STATES {
        ensure_eq!(info.armed, info.control != ControlMode::Off);
    }
    Ok(())
}

fn arm_switch_must_be_toggled() -> TestResult {
    let cfg = RcMapConfig::default();
    let mut d = EventDetector::default();
    let mut rc = RcSample::default();
    rc.ch[2] = 1000;
    rc.ch[4] = 2000; // switch already up at power-on
    let (_, e) = d.detect(&cfg, Some(&rc), ms(0), true, true, &[]);
    ensure!(e.contains(&Event::BootDone) && !e.contains(&Event::ArmRequest));
    let (_, e) = d.detect(&cfg, Some(&rc), ms(0), true, true, &[]);
    ensure!(!e.contains(&Event::ArmRequest), "must go down and up again");
    rc.ch[4] = 1000;
    d.detect(&cfg, Some(&rc), ms(0), true, true, &[]);
    rc.ch[4] = 2000;
    let (_, e) = d.detect(&cfg, Some(&rc), ms(0), true, true, &[]);
    ensure!(e.contains(&Event::ArmRequest));
    // RC older than rc.timeout_ms (500 ms) is lost.
    let (c, e) = d.detect(&cfg, Some(&rc), ms(600), true, true, &[]);
    ensure!(e.contains(&Event::RcLost) && !c.rc_ok);
    // Requests from the console come through as events.
    let (_, e) = d.detect(&cfg, None, ms(700), true, true, &[Event::DisarmRequest]);
    ensure!(e.contains(&Event::DisarmRequest));
    Ok(())
}

/// RC with the given arm switch and throttle position, received at `t` ms.
fn rc_at(t: u64, switch_us: u16, throttle_us: u16) -> RcSample {
    let mut rc = RcSample { t: ms(t), ..Default::default() };
    rc.ch[2] = throttle_us;
    rc.ch[4] = switch_us;
    rc
}

fn arm_switch_down_disarms_after_a_dropout() -> TestResult {
    let cfg = RcMapConfig::default();
    let mut d = EventDetector::default();
    let mut run = |rc: RcSample, now: u64| d.detect(&cfg, Some(&rc), ms(now), true, true, &[]).1;
    run(rc_at(0, 1000, 1000), 0);
    ensure!(run(rc_at(10, 2000, 1000), 10).contains(&Event::ArmRequest));
    // Switch still up when RC comes back: nothing happens until it's moved, then it disarms at once.
    ensure!(run(rc_at(10, 2000, 1000), 600).contains(&Event::RcLost));
    let e = run(rc_at(700, 2000, 1000), 700);
    ensure!(e.contains(&Event::RcRestored) && !e.contains(&Event::ArmRequest) && !e.contains(&Event::DisarmRequest));
    ensure!(run(rc_at(710, 1000, 1000), 710).contains(&Event::DisarmRequest), "the first flip down disarms");
    ensure!(run(rc_at(720, 2000, 1000), 720).contains(&Event::ArmRequest));
    // Switch moved down while RC was lost: disarms as soon as RC is back.
    run(rc_at(720, 2000, 1000), 1300);
    ensure!(run(rc_at(1400, 1000, 1000), 1400).contains(&Event::DisarmRequest));
    // Switch down before and after a dropout: it didn't move, so a vehicle armed by a ground station stays armed.
    run(rc_at(1400, 1000, 1000), 2000);
    ensure!(!run(rc_at(2100, 1000, 1000), 2100).contains(&Event::DisarmRequest));
    Ok(())
}

fn refused_disarm_is_sent_again_at_low_throttle() -> TestResult {
    let cfg = RcMapConfig::default();
    let mut d = EventDetector::default();
    let mut disarms = |t: u64, switch_us: u16, throttle_us: u16| {
        let (_, e) = d.detect(&cfg, Some(&rc_at(t, switch_us, throttle_us)), ms(t), true, true, &[]);
        e.contains(&Event::DisarmRequest)
    };
    disarms(0, 1000, 1000);
    disarms(10, 2000, 1000); // armed
    ensure!(disarms(20, 1000, 1600), "sent at the flip, so the refusal is logged");
    ensure!(!disarms(30, 1000, 1600), "throttle still up");
    ensure!(disarms(40, 1000, 1000), "sent again once the throttle is down");
    ensure!(!disarms(50, 1000, 1000), "only once");
    // Moving the switch back up cancels it.
    disarms(60, 2000, 1000);
    disarms(70, 1000, 1600);
    disarms(80, 2000, 1600);
    ensure!(!disarms(90, 2000, 1000));
    // With the switch down the whole time, the throttle alone never disarms.
    let mut d = EventDetector::default();
    for (t, throttle) in [(0, 1000), (10, 1600), (20, 1000)] {
        let (_, e) = d.detect(&cfg, Some(&rc_at(t, 1000, throttle)), ms(t), true, true, &[]);
        ensure_eq!(e.contains(&Event::DisarmRequest), t == 0); // once when first seen, while still disarmed
    }
    Ok(())
}
