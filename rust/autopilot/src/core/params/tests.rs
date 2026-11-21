//! Tests for `core/params`. PC: `python tools/test.py params`. Teensy: `python tools/test.py params --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("core/params": set_get_range_and_lines, validate_finds_duplicate_names);

#[derive(Default)]
struct Demo {
    gain: f32,
    osr: i32,
}
crate::impl_params!(Demo {
    gain: Float "stab.roll_kp" [0, 10] LIVE "P",
    osr: Int "baro.osr" [256, 4096] RESTART "osr",
});

fn set_get_range_and_lines() -> TestResult {
    let mut d = Demo { gain: 1.0, osr: 4096 };
    ensure_eq!(d.count(), 2);
    ensure_eq!(d.set("stab.roll_kp", 2.5), SetResult::Ok);
    ensure_eq!(d.gain, 2.5);
    ensure_eq!(d.set("stab.roll_kp", 20.0), SetResult::OutOfRange);
    ensure_eq!(d.set_from_text("baro.osr", "1024"), SetResult::Ok);
    ensure_eq!(d.osr, 1024);
    ensure_eq!(d.set_from_text("baro.osr", "abc"), SetResult::BadValue);
    ensure_eq!(d.apply_line("baro.osr = 512\r"), SetResult::Ok);
    ensure_eq!(d.osr, 512);
    ensure_eq!(d.apply_line("# comment"), SetResult::Ok);
    ensure_eq!(d.apply_line("nope=1"), SetResult::UnknownName);
    let mut s: heapless::String<48> = heapless::String::new();
    d.format_line(1, &mut s);
    ensure_eq!(s.as_str(), "baro.osr=512\n");
    ensure!(validate(&d).is_ok());
    Ok(())
}

#[derive(Default)]
struct Twice {
    a: f32,
    b: f32,
}
crate::impl_params!(Twice {
    a: Float "same.name" [0, 1] LIVE "a",
    b: Float "same.name" [0, 1] LIVE "b",
});

fn validate_finds_duplicate_names() -> TestResult {
    let t = Twice::default();
    ensure!(validate(&t).is_err(), "two parameters called same.name");
    ensure_eq!(t.a + t.b, 0.0);
    Ok(())
}
