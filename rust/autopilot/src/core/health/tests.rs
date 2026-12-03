//! Tests for `core/health`. PC: `python tools/test.py health`. Teensy: `python tools/test.py health --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("core/health": goes_ok_then_stale_without_samples, repeated_errors_fault_the_device);

fn goes_ok_then_stale_without_samples() -> TestResult {
    let mut h = Health::default();
    ensure_eq!(h.state(), HealthState::Off);
    h.starting(ms(0));
    ensure_eq!(h.state(), HealthState::Starting);
    h.sample_ok(ms(10));
    ensure!(h.ok());
    h.update(ms(50), Duration::from_ms(100));
    ensure!(h.ok(), "40 ms without a sample is still fresh");
    h.update(ms(200), Duration::from_ms(100));
    ensure_eq!(h.state(), HealthState::Stale);
    h.sample_ok(ms(210));
    ensure!(h.ok());
    ensure_eq!(h.ok_count(), 2);
    Ok(())
}

fn repeated_errors_fault_the_device() -> TestResult {
    let mut h = Health::default();
    h.sample_ok(ms(0));
    ensure!(!h.error(3));
    ensure!(!h.error(3));
    h.sample_ok(ms(1)); // a good sample resets the run of errors
    ensure!(!h.error(3));
    ensure!(!h.error(3));
    ensure!(h.error(3), "third error in a row asks for a restart");
    ensure_eq!(h.state(), HealthState::Fault);
    ensure_eq!(h.error_count(), 5);
    Ok(())
}
