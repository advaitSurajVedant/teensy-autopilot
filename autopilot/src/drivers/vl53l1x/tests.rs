//! Tests for the VL53L1X rangefinder driver. PC: `python tools/test.py vl53l1x`.
//! Teensy (logic + real sensor): `python tools/test.py vl53l1x --board`.
//! Full bring-up with a report: `python tools/bench.py run range`.
use core::cell::{Cell, RefCell};

use super::*;
use crate::testkit::board::run_i2c;
use crate::testkit::prelude::*;

crate::cases!("drivers/vl53l1x":
    boot_ready_bit_allows_other_status_flags,
    waits_after_reset_release_before_i2c,
    boots_configures_and_measures,
    missing_sensor_faults_and_retries,
    calibration_yields_and_times_out,
    board_test_passes_on_a_fake_chip;
    on_board: measures_a_distance,
);

/// Register map of a simulated VL53L1X (16-bit register addresses, only the low
/// 512 are kept). It is always booted and always has a measurement ready.
struct Chip {
    regs: [u8; 512],
    distance_mm: u16,
    range_status: u8,
}

fn calibration_yields_and_times_out() -> TestResult {
    let mut chip = Chip::new(300);
    let reads = Cell::new(0);
    let mut bus = FakeI2c::new(|a, w, r| {
        let ok = chip.handle(a, w, r);
        if w == [0, 0x31] && !r.is_empty() {
            reads.set(reads.get() + 1);
            // Eventually ready so the old blocking implementation fails the
            // assertion instead of hanging the PC test indefinitely.
            if reads.get() < 20 { r[0] ^= 1; }
        }
        ok
    });
    let pin = Cell::new(true);
    let mut dev = Vl53l1x::new(FakePin(&pin));
    dev.begin(ms(0));
    dev.poll(&mut bus, ms(10)); // release reset
    dev.poll(&mut bus, ms(15)); // boot and begin calibration
    ensure!(reads.get() <= 1, "initialization busy-waits for data ready");
    dev.poll(&mut bus, ms(20));
    dev.poll(&mut bus, ms(600));
    ensure_eq!(dev.health.state(), crate::core::HealthState::Fault);
    ensure!(!pin.get(), "failed calibration returns to reset");
    Ok(())
}

impl Chip {
    fn new(distance_mm: u16) -> Self {
        let mut regs = [0u8; 512];
        regs[0x00E5] = 1; // FIRMWARE__SYSTEM_STATUS: booted
        Self { regs, distance_mm, range_status: 9 } // 9 = valid range
    }

    fn handle(&mut self, addr: u8, w: &[u8], r: &mut [u8]) -> bool {
        if addr != 0x29 || w.len() < 2 {
            return false;
        }
        let reg = u16::from_be_bytes([w[0], w[1]]) as usize;
        for (i, &b) in w[2..].iter().enumerate() {
            if let Some(slot) = self.regs.get_mut(reg + i) {
                *slot = b;
            }
        }
        match reg {
            // GPIO__TIO_HV_STATUS: report "data ready" for whatever polarity is set.
            0x0031 => r.fill(((self.regs[0x0030] & 0x10) == 0) as u8),
            // RESULT__RANGE_STATUS: 17 bytes, distance in bytes 13..14.
            0x0089 if r.len() == 17 => {
                r.fill(0);
                r[0] = self.range_status;
                r[13..15].copy_from_slice(&self.distance_mm.to_be_bytes());
            }
            _ => {
                for (i, b) in r.iter_mut().enumerate() {
                    *b = self.regs.get(reg + i).copied().unwrap_or(0);
                }
            }
        }
        true
    }
}

fn boots_configures_and_measures() -> TestResult {
    let chip = RefCell::new(Chip::new(1234));
    let mut bus = FakeI2c::new(|a, w, r| chip.borrow_mut().handle(a, w, r));
    let xshut = Cell::new(true);
    let mut range = Vl53l1x::new(FakePin(&xshut));
    range.configure(&Vl53l1xConfig::default());

    range.begin(ms(0));
    ensure!(!xshut.get(), "held in reset first");
    let mut t = ms(0);
    for _ in 0..20 {
        t = range.poll(&mut bus, t);
    }
    ensure!(xshut.get(), "released from reset");
    let s = some!(range.slot.take());
    ensure_eq!(s.distance_mm, 1234);
    ensure_eq!(s.status, 0);
    ensure!(range.health.ok());
    ensure_eq!(range.invalid_readings(), 0);
    Ok(())
}

fn missing_sensor_faults_and_retries() -> TestResult {
    let mut bus = FakeI2c::new(|_, _, _| false); // nothing answers
    let xshut = Cell::new(true);
    let mut range = Vl53l1x::new(FakePin(&xshut));
    range.configure(&Vl53l1xConfig::default());
    range.begin(ms(0));
    let mut t = ms(0);
    while t < ms(200) {
        t = range.poll(&mut bus, t).max(t + crate::core::Duration::from_us(100));
    }
    ensure_eq!(range.health.state(), crate::core::HealthState::Fault);
    ensure!(!xshut.get(), "back in reset while it waits to retry");
    // Retries 1 s after the fault (~110 ms), and gives up again 100 ms later.
    while t < ms(1150) {
        t = range.poll(&mut bus, t).max(t + crate::core::Duration::from_us(100));
    }
    ensure!(xshut.get(), "released again for the retry");
    Ok(())
}

// ---------------------------------------------------------------- on the board

/// The real VL53L1X comes out of reset (XSHUT, pin 32), boots at 0x29 and measures.
/// Point it at something 10 cm - 2 m away (a hand or a wall) while it runs (1.5 s).
fn measures_a_distance(board: &mut Board) -> TestResult {
    let mut range = Vl53l1x::new(&mut *board.xshut);
    range.configure(&Vl53l1xConfig::default());
    let mut valid = 0;
    let mut last = RangeSample::default();
    // The driver holds the XSHUT pin, so run it on the bus directly (same as board.run_i2c).
    run_i2c(&mut board.i2c, board.now, &mut range, 1500, |r| {
        if let Some(s) = r.slot.take() {
            last = s;
            valid += (s.status == 0) as u32;
        }
    });
    ensure!(
        range.health.state() != crate::core::HealthState::Fault,
        "VL53L1X initialization failed; last boot register {:?} (None = bus read failed); inspect I2C errors before assuming wiring", range.last_boot_status()
    );
    ensure!(valid >= 5, "{valid} valid readings (last status {}): nothing in range?", last.status);
    ensure!((10..4000).contains(&last.distance_mm), "{} mm", last.distance_mm);
    Ok(())
}

fn board_test_passes_on_a_fake_chip() -> TestResult {
    let mut chip = Chip::new(500);
    simulate(|addr, w, r| chip.handle(addr, w, r)).run(measures_a_distance)
}

fn waits_after_reset_release_before_i2c() -> TestResult {
    let reads = Cell::new(0);
    let mut bus = FakeI2c::new(|_, _, _| { reads.set(reads.get() + 1); false });
    let pin = Cell::new(true);
    let mut dev = Vl53l1x::new(FakePin(&pin));
    dev.begin(ms(0));
    dev.poll(&mut bus, ms(10));
    dev.poll(&mut bus, ms(10));
    dev.poll(&mut bus, ms(14));
    ensure!(reads.get() == 0, "queried sensor before 5 ms boot settling");
    dev.poll(&mut bus, ms(15));
    ensure_eq!(reads.get(), 1);
    Ok(())
}

fn boot_ready_bit_allows_other_status_flags() -> TestResult {
    let mut chip = Chip::new(500);
    chip.regs[0xE5] = 3; // boot-ready bit plus an unrelated status bit
    let mut bus = FakeI2c::new(|a, w, r| chip.handle(a, w, r));
    let pin = Cell::new(true);
    let mut dev = Vl53l1x::new(FakePin(&pin));
    dev.begin(ms(0));
    let mut t = ms(0);
    for _ in 0..30 { t = dev.poll(&mut bus, t); }
    ensure!(dev.slot.take().is_some(), "boot-ready flag was ignored");
    Ok(())
}
