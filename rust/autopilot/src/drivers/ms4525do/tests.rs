//! Tests for the MS4525DO airspeed driver. PC: `python tools/test.py ms4525`.
//! Teensy (logic + real sensor): `python tools/test.py ms4525 --board`.
//! Full bring-up with a report: `python tools/bench.py run airspeed`.
use core::cell::Cell;

use super::*;
use crate::drivers::{I2cDevice, I2cDriver};
use crate::testkit::prelude::*;

crate::cases!("drivers/ms4525do":
    changing_pressure_config_rezeros,
    stale_and_fault_never_publish_or_calibrate,
    type_b_and_temperature_endpoints,
    decode_and_airspeed,
    zeroes_at_startup,
    board_test_passes_on_a_fake_chip;
    on_board: reads_still_air,
);

/// The 4 bytes the sensor sends for a reading. Also used by the I2C manager tests.
pub fn encode4525(counts: u16, temp: u16, status: u8) -> [u8; 4] {
    [
        (status << 6) | ((counts >> 8) as u8 & 0x3F),
        counts as u8,
        (temp >> 3) as u8,
        ((temp & 7) << 5) as u8,
    ]
}

fn decode_and_airspeed() -> TestResult {
    let mut c = Ms4525Config::default();
    let (s, p, t) = decode(encode4525(8192, 1023, 0), &c);
    ensure_eq!(s, Status::Normal);
    ensure!(p.abs() < 1.0, "mid-scale is zero pressure, got {p}");
    ensure_near!(t, 1023.0 * 200.0 / 2047.0 - 50.0, 0.01);
    let full = encode4525((0.9 * 16383.0) as u16, 0, 0);
    ensure_near!(decode(full, &c).1, 6894.757, 2.0);
    c.reverse = 1;
    ensure_near!(decode(full, &c).1, -6894.757, 2.0);
    ensure_eq!(decode(encode4525(8192, 0, 2), &c).0, Status::Stale);
    ensure_near!(airspeed_from_pressure(61.25, 1.225), 10.0, 1e-3);
    Ok(())
}

fn zeroes_at_startup() -> TestResult {
    let counts = Cell::new(8300u16);
    let mut bus = FakeI2c::new(|_, _, r| {
        if r.len() == 4 {
            r.copy_from_slice(&encode4525(counts.get(), 1000, 0));
        }
        true
    });
    let mut air = Ms4525do::new();
    air.configure(&Ms4525Config {
        zero_samples: 10,
        ..Default::default()
    });
    air.begin(ms(0));
    for t in 0..=400 {
        air.poll(&mut bus, ms(t));
    }
    ensure!(air.zeroed());
    ensure!(air.slot.latest().diff_pa.abs() < 0.01, "zeroed at rest");
    counts.set(8400);
    for t in 401..=500 {
        air.poll(&mut bus, ms(t));
    }
    ensure!(air.slot.latest().diff_pa > 50.0);
    ensure!(air.slot.latest().airspeed_mps > 5.0);
    Ok(())
}

// ---------------------------------------------------------------- on the board

/// The real MS4525DO answers at 0x28, zeroes itself and reads about 0 m/s in still air.
/// Keep the pitot tube out of drafts while it runs (2 s).
fn reads_still_air(board: &mut Board) -> TestResult {
    let mut air = Ms4525do::new();
    air.configure(&Ms4525Config::default());
    let mut samples = 0;
    let mut last = AirspeedSample::default();
    board.run_i2c(&mut air, 2000, |a| {
        if let Some(s) = a.slot.take() {
            samples += 1;
            last = s;
        }
    });
    ensure!(air.zeroed(), "never zeroed: MS4525DO not answering at 0x28 (SDA 18, SCL 19, 3.3 V)?");
    ensure!(samples >= 20, "only {samples} samples after zeroing");
    ensure!(air.health.ok(), "health {}", air.health.state().as_str());
    ensure!(air.zero_offset().abs() < 500.0, "zero offset {} Pa (sensor or range setting wrong?)", air.zero_offset());
    ensure!(last.airspeed_mps.abs() < 3.0, "{} m/s in still air", last.airspeed_mps);
    ensure!((-10.0..60.0).contains(&last.temp_c), "{} C", last.temp_c);
    Ok(())
}

fn board_test_passes_on_a_fake_chip() -> TestResult {
    simulate(|addr, _, r| {
        if addr != 0x28 || r.len() != 4 {
            return false;
        }
        r.copy_from_slice(&encode4525(8192, 768, 0)); // zero pressure, 25 C
        true
    })
    .run(reads_still_air)
}

fn changing_pressure_config_rezeros() -> TestResult {
    let mut bus = FakeI2c::new(|_, _, r| {
        r.copy_from_slice(&encode4525(8300, 768, 0)); true
    });
    let mut c = Ms4525Config { zero_samples: 2, ..Default::default() };
    let mut air = Ms4525do::new();
    air.configure(&c);
    air.begin(ms(0));
    for t in 0..100 { air.poll(&mut bus, ms(t)); }
    ensure!(air.zeroed());
    c.reverse = 1;
    air.configure(&c);
    ensure!(!air.zeroed(), "old zero offset has wrong sign after tube reversal");
    ensure!(air.slot.take().is_none());
    for t in 100..200 { air.poll(&mut bus, ms(t)); }
    ensure!(air.zeroed());
    ensure!(air.slot.latest().diff_pa.abs() < 0.01);
    c.period_ms = 10;
    air.configure(&c);
    ensure!(air.zeroed(), "rate-only changes must preserve calibration");
    Ok(())
}

fn stale_and_fault_never_publish_or_calibrate() -> TestResult {
    for status in [1, 2, 3] {
        let mut bus = FakeI2c::new(|_, _, r| {
            r.copy_from_slice(&encode4525(8192, 768, status)); true
        });
        let mut air = Ms4525do::new();
        air.configure(&Ms4525Config { zero_samples: 2, ..Default::default() });
        air.begin(ms(0));
        for t in 0..100 { air.poll(&mut bus, ms(t)); }
        ensure!(!air.zeroed());
        ensure!(air.slot.take().is_none());
    }
    Ok(())
}

fn type_b_and_temperature_endpoints() -> TestResult {
    let c = Ms4525Config { output_type: 1, ..Default::default() };
    ensure_near!(decode(encode4525(819, 0, 0), &c).1, -6894.757, 2.0);
    let (_, pa, temp) = decode(encode4525(15564, 2047, 0), &c);
    ensure_near!(pa, 6894.757, 2.0);
    ensure_near!(temp, 150.0, 0.01);
    ensure_near!(decode(encode4525(8192, 0, 0), &c).2, -50.0, 0.01);
    Ok(())
}
