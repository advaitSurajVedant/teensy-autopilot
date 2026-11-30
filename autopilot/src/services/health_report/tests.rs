//! Tests for the health report lines. PC: `python tools/test.py health_report`.
//! Teensy: `python tools/test.py health_report --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("services/health_report": rate_is_samples_per_second, schema_line);

fn rate_is_samples_per_second() -> TestResult {
    let mut h = Health::default();
    let mut rep = HealthReporter::default();
    let mut log = CaptureLog::default();
    rep.report(&[("baro", h)], ms(1000), &mut log);
    for t in (1001..=2000).step_by(10) {
        h.sample_ok(ms(t));
    }
    rep.report(&[("baro", h)], ms(2000), &mut log);
    ensure!(log.contains("health,2000000,baro,ok,100,0,100.0"), "{}", log.0.as_str());
    Ok(())
}

fn schema_line() -> TestResult {
    let mut log = CaptureLog::default();
    write_schema(&mut log, "baro", "pressure_pa,temp_c");
    ensure_eq!(log.0.as_str(), "#schema,baro,t_us,pressure_pa,temp_c\n");
    Ok(())
}
