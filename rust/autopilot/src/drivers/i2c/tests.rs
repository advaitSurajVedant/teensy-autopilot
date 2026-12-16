//! Tests for the I2C bus manager. PC: `python tools/test.py i2c`.
//! Teensy (logic + real bus): `python tools/test.py i2c --board`.
use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};

use super::*;
use crate::core::Duration;
use crate::drivers::ms4525do::{tests::encode4525, Ms4525Config, Ms4525do};
use crate::drivers::ms5611::{tests::FakeBaro, Ms5611, Ms5611Config};
use crate::drivers::DeviceInfo;
use crate::testkit::prelude::*;

crate::cases!("drivers/i2c":
    recovery_releases_partial_transfer_and_bounds_stuck_clock,
    schedules_devices_and_counts_per_device,
    rejects_two_devices_on_one_address,
    scan_does_not_read_sensor_payloads,
    board_test_passes_on_a_fake_bus;
    on_board: sensors_answer_on_the_bus,
);

// The manager reads time through a plain function, so the test drives its own clock.
static CLOCK_US: AtomicU32 = AtomicU32::new(0);
fn fake_clock() -> Instant {
    Instant::from_us(CLOCK_US.load(Ordering::Relaxed) as u64)
}
fn advance_to(t: Instant) {
    let us = t.as_us().max(fake_clock().as_us()) as u32;
    CLOCK_US.store(us, Ordering::Relaxed);
}

/// Baro (0x77) and airspeed (0x28) on one bus, run the way the sensors task does it:
/// `run()`, sleep until the returned time, repeat.
fn schedules_devices_and_counts_per_device() -> TestResult {
    CLOCK_US.store(0, Ordering::Relaxed);
    let chip = RefCell::new(FakeBaro::new());
    let bus = FakeI2c::new(|a, w, r| match a {
        0x77 => chip.borrow_mut().handle(a, w, r),
        0x28 => {
            if r.len() == 4 {
                r.copy_from_slice(&encode4525(8192, 1000, 0));
            }
            true
        }
        _ => false,
    });
    let mut baro = Ms5611::new();
    let mut air = Ms4525do::new();
    baro.configure(&Ms5611Config::default());
    air.configure(&Ms4525Config::default());
    let mut i2c: I2cManager<_, 2> = I2cManager::new(bus, fake_clock);
    {
        let mut devices: [Device<'_, _>; 2] = [&mut baro, &mut air];
        ensure!(I2cManager::check(&devices).is_ok());
        i2c.begin(&mut devices);
    }
    let (mut baro_samples, mut air_samples, mut runs) = (0u32, 0u32, 0u32);
    while fake_clock() < ms(1000) {
        let next = {
            let mut devices: [Device<'_, _>; 2] = [&mut baro, &mut air];
            i2c.run(&mut devices)
        };
        runs += 1;
        baro_samples += baro.slot.take().is_some() as u32;
        air_samples += air.slot.take().is_some() as u32;
        advance_to(next.max(fake_clock() + Duration::from_us(100)));
    }
    // OSR 4096: ~9 ms per conversion, so ~100 pressure samples in 1 s (minus the
    // temperature conversions). Airspeed spends its first 50 samples zeroing.
    ensure!((80..=110).contains(&baro_samples), "{baro_samples} baro samples");
    ensure_eq!(air_samples, 0);
    ensure!(runs < 600, "sleeps between deadlines instead of spinning: {runs} runs");
    let s = i2c.stats();
    ensure!(s[1].transactions >= 49, "airspeed polled {} times", s[1].transactions);
    ensure_eq!((s[0].errors, s[1].errors), (0, 0));
    ensure!(baro.health().ok());

    // Unplug the baro: its errors are charged to it, not to the airspeed sensor.
    chip.borrow_mut().alive = false;
    while fake_clock() < ms(1500) {
        let next = {
            let mut devices: [Device<'_, _>; 2] = [&mut baro, &mut air];
            i2c.run(&mut devices)
        };
        advance_to(next.max(fake_clock() + Duration::from_us(100)));
    }
    let s = i2c.stats();
    ensure!(s[0].errors > 0 && s[1].errors == 0, "baro {} errors, airspeed {}", s[0].errors, s[1].errors);
    ensure!(air.slot.take().is_some(), "airspeed keeps working");

    let mut devices: [Device<'_, _>; 2] = [&mut baro, &mut air];
    ensure!(i2c.restart(&mut devices, "airspeed"));
    ensure!(!i2c.restart(&mut devices, "nope"));
    let mut log = CaptureLog::default();
    i2c.report(&devices, &mut log);
    ensure!(log.contains(",baro,119,"), "{}", log.0.as_str());
    ensure_eq!(i2c.scan().as_slice(), &[0x28]);
    Ok(())
}

fn rejects_two_devices_on_one_address() -> TestResult {
    let mut a = Ms5611::new();
    let mut b = Ms5611::new();
    type Bus = FakeI2c<fn(u8, &[u8], &mut [u8]) -> bool>;
    let devices: [Device<'_, Bus>; 2] = [&mut a, &mut b];
    let clash = some!(I2cManager::<Bus, 2>::check(&devices).err());
    ensure_eq!((clash.first, clash.second, clash.address), ("baro", "baro", 0x77));
    Ok(())
}

// ---------------------------------------------------------------- on the board

/// The V0 sensors and their addresses (the rangefinder is held in reset by XSHUT
/// unless its own test is running, so it isn't expected here).
const EXPECTED: [(u8, &str); 3] = [(0x28, "airspeed"), (0x4A, "imu"), (0x77, "baro")];

/// The real bus works (not stuck low) and at least one sensor answers. The failure
/// message lists what answered and what didn't.
fn sensors_answer_on_the_bus(board: &mut Board) -> TestResult {
    let mut found: heapless::Vec<u8, 32> = heapless::Vec::new();
    for addr in 0x08..=0x77u8 {
        if board.i2c.write(addr, &[]).is_ok() {
            let _ = found.push(addr);
        }
    }
    let missing: heapless::Vec<&str, 3> =
        EXPECTED.iter().filter(|(a, _)| !found.contains(a)).map(|(_, n)| *n).collect();
    ensure!(!found.is_empty(), "nothing answers: check SDA 18, SCL 19, 3.3 V and the pull-ups");
    ensure!(missing.is_empty(), "answering: {:x?}; missing: {:?}", found.as_slice(), missing.as_slice());
    Ok(())
}

fn board_test_passes_on_a_fake_bus() -> TestResult {
    simulate(|addr, _, _| EXPECTED.iter().any(|(a, _)| *a == addr)).run(sensors_answer_on_the_bus)
}

fn scan_does_not_read_sensor_payloads() -> TestResult {
    let mut bus: I2cManager<_, 0> = I2cManager::new(
        FakeI2c::new(|addr, w, r| addr == 0x4A && w.is_empty() && r.is_empty()),
        fake_clock,
    );
    ensure_eq!(bus.scan().as_slice(), &[0x4A]);
    // The hardware-test scan must also avoid consuming an SHTP header or ADC byte.
    simulate(|addr, w, r| {
        EXPECTED.iter().any(|(a, _)| *a == addr) && w.is_empty() && r.is_empty()
    }).run(sensors_answer_on_the_bus)
}

fn recovery_releases_partial_transfer_and_bounds_stuck_clock() -> TestResult {
    struct Lines { scl: bool, sda: bool, pulses: u32, waits: u32, stuck: bool }
    impl RecoveryLines for Lines {
        fn scl(&mut self, high: bool) {
            if high && !self.scl { self.pulses += 1; }
            self.scl = high;
        }
        fn sda(&mut self, high: bool) { self.sda = high; }
        fn levels(&self) -> (bool, bool) {
            (self.scl && !self.stuck, self.sda && self.pulses >= 9)
        }
        fn delay(&mut self) { self.waits += 1; }
    }
    let mut lines = Lines { scl: true, sda: true, pulses: 0, waits: 0, stuck: false };
    ensure!(clear_bus(&mut lines));
    ensure_eq!(lines.pulses, 10); // nine recovery clocks and STOP
    lines.stuck = true;
    lines.waits = 0;
    ensure!(!clear_bus(&mut lines));
    ensure!(lines.waits <= 25, "unbounded clock stretch recovery");
    Ok(())
}
