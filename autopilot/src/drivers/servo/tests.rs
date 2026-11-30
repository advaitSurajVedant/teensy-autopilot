//! Tests for the servo pulse scheduler. PC: `python tools/test.py servo`.
//! Teensy: `python tools/test.py servo --board`. With a scope or servo: `python tools/bench.py run pwm`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("drivers/servo":
    pulses_have_the_commanded_width_and_frame_is_20ms,
    all_off_means_no_edges,
);

/// Plays the interrupt over one frame and returns each channel's high time and the frame length.
fn measure(s: &mut FrameScheduler) -> ([u32; CHANNELS], u32) {
    let mut t = 0u32;
    let mut width = [0u32; CHANNELS];
    let first = s.next();
    t += first.next_in_us;
    loop {
        let e = s.next();
        if e.set != 0 || (e.clear == 0 && e.set == 0) {
            return (width, t);
        }
        for ch in 0..CHANNELS {
            if e.clear & (1 << ch) != 0 {
                width[ch] = t; // every channel rises at the start of the frame
            }
        }
        t += e.next_in_us;
    }
}

fn pulses_have_the_commanded_width_and_frame_is_20ms() -> TestResult {
    let mut s = FrameScheduler::new(50);
    s.set(0, 1500);
    s.set(3, 1000);
    s.set(7, 2000);
    s.set(8, 1000); // same width as channel 3: cleared together
    ensure!(!s.set(1, 3000), "3000 µs is out of range");
    let (w, frame) = measure(&mut s);
    ensure_eq!((w[0], w[3], w[8], w[7], w[1]), (1500, 1000, 1000, 2000, 0));
    ensure_eq!(frame, 20_000);
    Ok(())
}

fn all_off_means_no_edges() -> TestResult {
    let mut s = FrameScheduler::new(50);
    ensure_eq!(s.next(), Edge { set: 0, clear: 0, next_in_us: 20_000 });
    Ok(())
}
