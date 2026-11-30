//! Tests for the pieces every driver shares. PC: `python tools/test.py device`.
//! Teensy: `python tools/test.py device --board`.
use super::*;
use crate::core::HealthState;
use crate::messages::BaroSample;
use crate::testkit::prelude::*;

crate::cases!("drivers/device":
    slot_hands_out_each_sample_once,
    invalid_readings_are_logged_not_used,
    port_stats_log_line,
);

fn baro(t: u64, pa: f32) -> BaroSample {
    BaroSample { t: ms(t), pressure_pa: pa, temp_c: 20.0 }
}

fn slot_hands_out_each_sample_once() -> TestResult {
    let mut slot: Slot<BaroSample> = Slot::default();
    let mut health = Health::default();
    ensure!(slot.take().is_none());
    slot.publish(baro(10, 101_000.0), ms(10), &mut health);
    ensure_eq!(health.state(), HealthState::Ok);
    ensure_eq!(some!(slot.take()).pressure_pa, 101_000.0);
    ensure!(slot.take().is_none(), "already taken");
    ensure_eq!(slot.latest().pressure_pa, 101_000.0);
    ensure!(slot.take_log_line().is_some());
    ensure!(slot.take_log_line().is_none(), "logged once");
    Ok(())
}

fn invalid_readings_are_logged_not_used() -> TestResult {
    let mut slot: Slot<BaroSample> = Slot::default();
    slot.publish_invalid(baro(5, -1.0));
    ensure!(slot.take().is_none(), "not a usable sample");
    let mut line = some!(slot.take_log_line());
    ensure!(line.finish().starts_with("baro,5000,"), "{}", line.as_str());
    Ok(())
}

fn port_stats_log_line() -> TestResult {
    let s = PortStats { rx_bytes: 10, tx_bytes: 20, rx_overruns: 1, rx_errors: 2, tx_dropped: 3 };
    let mut l = s.log("gps", ms(1));
    ensure_eq!(l.finish(), "uart,1000,gps,10,20,1,2,3\n");
    Ok(())
}
