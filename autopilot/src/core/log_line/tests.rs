//! Tests for `core/log_line`. PC: `python tools/test.py log_line`. Teensy: `python tools/test.py log_line --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("core/log_line": format_matches_cpp, long_lines_are_cut_not_corrupted);

fn format_matches_cpp() -> TestResult {
    let mut l = LogLine::start("baro", Instant::from_us(1234));
    l.f(101325.04, 1).u(7).s("ok");
    ensure_eq!(l.finish(), "baro,1234,101325.0,7,ok\n");
    Ok(())
}

fn long_lines_are_cut_not_corrupted() -> TestResult {
    let mut l = LogLine::start("x", Instant::ZERO);
    for _ in 0..100 {
        l.u(123456);
    }
    ensure!(l.overflowed());
    let text = l.finish();
    ensure!(text.ends_with('\n'), "still one line");
    ensure!(text.len() <= LOG_LINE_CAPACITY);
    Ok(())
}
