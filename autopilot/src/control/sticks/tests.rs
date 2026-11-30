//! Tests for the RC stick mapping. PC: `python tools/test.py sticks`. Teensy: `python tools/test.py sticks --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("control/sticks": centre_ends_and_throttle, invalid_rc_gives_neutral_sticks, channel_map_is_used);

fn centre_ends_and_throttle() -> TestResult {
    let ch = [1500, 2000, 1000, 1500, 1000, 1000, 1000, 1000];
    let p = pilot_from_rc(&ch, &StickConfig::default(), 3, true);
    ensure_eq!((p.roll, p.pitch, p.yaw), (0.0, 1.0, 0.0));
    ensure_eq!(p.throttle, 0.0);
    let ch = [2600, 400, 1750, 1500, 1000, 1000, 1000, 1000];
    let p = pilot_from_rc(&ch, &StickConfig::default(), 3, true);
    ensure_eq!((p.roll, p.pitch), (1.0, -1.0)); // clamped
    ensure_near!(p.throttle, 0.75, 1e-6);
    Ok(())
}

fn invalid_rc_gives_neutral_sticks() -> TestResult {
    let ch = [2000; 8];
    let p = pilot_from_rc(&ch, &StickConfig::default(), 3, false);
    ensure!(!p.valid);
    ensure_eq!((p.roll, p.pitch, p.yaw, p.throttle), (0.0, 0.0, 0.0, 0.0));
    ensure_eq!(p.raw, ch); // raw values still passed on (RC passthrough channels)
    Ok(())
}

fn channel_map_is_used() -> TestResult {
    let mut ch = [1500; 8];
    ch[5] = 2000; // channel 6
    let map = StickConfig { roll_ch: 6, ..Default::default() };
    ensure_eq!(pilot_from_rc(&ch, &map, 3, true).roll, 1.0);
    let map = StickConfig { roll_ch: 0, ..Default::default() }; // not mapped
    ensure_eq!(pilot_from_rc(&ch, &map, 3, true).roll, 0.0);
    Ok(())
}
