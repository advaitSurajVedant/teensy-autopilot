//! Tests for the AHRS estimator. PC: `python tools/test.py ahrs`.
//! Teensy: `python tools/test.py ahrs --board`.
use core::f32::consts::FRAC_PI_2;

use super::*;
use crate::testkit::prelude::*;

crate::cases!("estimation/ahrs":
    known_rotations_and_altitude,
    mounting_rotation_is_removed,
    altitude_is_zero_at_the_arming_reference,
);

fn known_rotations_and_altitude() -> TestResult {
    let h = libm::sqrtf(0.5);
    ensure_near!(quaternion_to_euler(h, h, 0.0, 0.0).0, FRAC_PI_2, 1e-5); // 90° roll
    ensure_near!(quaternion_to_euler(h, 0.0, 0.0, h).2, FRAC_PI_2, 1e-5); // 90° yaw
    ensure_near!(pressure_altitude(101_325.0 - 120.0, 101_325.0), 10.0, 0.2);
    Ok(())
}

fn mounting_rotation_is_removed() -> TestResult {
    let mut est = AhrsEstimator::default();
    let cfg = AhrsEstimatorConfig {
        mount_yaw_deg: 90.0,
        ..Default::default()
    };
    let h = libm::sqrtf(0.5);
    let mut i = SensorInputs {
        imu_ok: true,
        ..Default::default()
    };
    i.imu.qw = h;
    i.imu.qz = h;
    let s = est.update(&cfg, &i, Instant::ZERO);
    ensure!(s.yaw.abs() < 1e-5, "yaw {} after removing a 90° mount", s.yaw);
    Ok(())
}

fn altitude_is_zero_at_the_arming_reference() -> TestResult {
    let mut est = AhrsEstimator::default();
    let cfg = AhrsEstimatorConfig::default();
    let mut i = SensorInputs {
        imu_ok: true,
        baro_ok: true,
        baro_fresh: true,
        ..Default::default()
    };
    i.imu.qw = 1.0;
    i.baro.pressure_pa = 100_000.0;
    est.update(&cfg, &i, Instant::ZERO);
    est.on_arm();
    let s = est.update(&cfg, &i, Instant::from_ms(10));
    ensure!(s.alt_m.abs() < 0.5, "altitude {} m at the arming point", s.alt_m);
    i.baro.pressure_pa = 100_000.0 - 120.0; // about 10 m up
    let s = est.update(&cfg, &i, Instant::from_ms(20));
    ensure_near!(s.alt_m, 10.0, 0.5);
    Ok(())
}
