//! Tests for `core/time`. PC: `python tools/test.py time`. Teensy: `python tools/test.py time --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("core/time": periodic_skips_missed_periods, units_convert_and_never_go_negative);

fn periodic_skips_missed_periods() -> TestResult {
    let mut p = Periodic::new(Duration::from_ms(10));
    ensure!(p.ready(ms(0)));
    ensure!(!p.ready(ms(5)));
    ensure!(p.ready(ms(10)));
    ensure!(p.ready(ms(45)));
    ensure_eq!(p.missed(), 2);
    ensure!(!p.ready(ms(49)));
    ensure!(p.ready(ms(50)));
    ensure_eq!(p.next_due(ms(50)), ms(60));
    Ok(())
}

fn units_convert_and_never_go_negative() -> TestResult {
    ensure_eq!(Duration::from_hz(100), Duration::from_ms(10));
    ensure_eq!(Duration::from_hz(0), Duration::ZERO);
    ensure_eq!(ms(5) - ms(7), Duration::ZERO);
    ensure_eq!((ms(1) + Duration::from_us(250)).as_us(), 1250);
    ensure_near!(Duration::from_us(2500).as_secs_f32(), 0.0025, 1e-9);
    Ok(())
}
