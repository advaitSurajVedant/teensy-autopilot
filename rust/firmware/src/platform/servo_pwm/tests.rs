//! Board tests for the software servo PWM (PIT interrupt toggling the pins).
//! Teensy: `python tools/test.py servo_pwm --board`.
//!
//! **Unplug the ESC (or take the props off) first**: channel 1 (pin 2) outputs
//! 1000 µs pulses for a moment. For an ESC that is "motor off"; a servo moves to one end.
use super::*;
use crate::platform::clock::now_us;
use autopilot::testkit::prelude::*;

autopilot::cases!("platform/servo_pwm": on_board: pulses_have_the_right_width_and_rate);

const CH: usize = 0; // channel 1, pin 2
const PULSE_US: u16 = 1000;

/// Watches channel 1's pin for 150 ms (about 7 frames at 50 Hz) and times every edge.
fn pulses_have_the_right_width_and_rate(_: &mut Board) -> TestResult {
    let before = with(|f| f.pulse(CH));
    ensure!(before.is_some(), "the selftest firmware installs the servo outputs at boot");
    with(|f| {
        f.set_rate(50);
        f.set(CH, PULSE_US)
    });

    let mut widths: heapless::Vec<u64, 16> = heapless::Vec::new();
    let mut periods: heapless::Vec<u64, 16> = heapless::Vec::new();
    let (mut was_high, mut rise, mut last_rise) = (output_is_high(CH), None, None);
    let start = now_us();
    while now_us() - start < 150_000 {
        let high = output_is_high(CH);
        let t = now_us();
        if high && !was_high {
            if let Some(prev) = last_rise {
                let _ = periods.push(t - prev);
            }
            last_rise = Some(t);
            rise = Some(t);
        } else if !high && was_high {
            if let Some(r) = rise.take() {
                let _ = widths.push(t - r);
            }
        }
        was_high = high;
    }
    with(|f| f.off(CH)); // back to no pulses

    ensure!(widths.len() >= 5, "{} pulses in 150 ms (is the PIT interrupt running?)", widths.len());
    for &w in &widths {
        ensure_near!(w, PULSE_US, 10);
    }
    for &p in &periods {
        ensure_near!(p, 20_000, 50);
    }
    Ok(())
}
