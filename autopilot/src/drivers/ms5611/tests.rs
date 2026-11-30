//! Tests for the MS5611 barometer driver. PC: `python tools/test.py ms5611`.
//! Teensy (logic + real sensor): `python tools/test.py ms5611 --board`.
//! Full bring-up with a report: `python tools/bench.py run baro`.
use core::cell::RefCell;

use super::*;
use crate::drivers::{DeviceInfo, I2cDevice, I2cDriver};
use crate::testkit::prelude::*;

crate::cases!("drivers/ms5611":
    command_and_read_have_separate_transactions,
    conversion_wait_starts_after_command_transfer,
    crc_and_compensation_match_datasheet,
    samples_and_recovers_after_unplug,
    rejects_bad_crc,
    board_test_passes_on_a_fake_chip;
    on_board: reads_room_pressure,
);

/// Answers like a real MS5611 (datasheet example calibration and readings).
/// Also used by the I2C manager tests.
pub struct FakeBaro {
    pub prom: [u16; 8],
    pub alive: bool,
    last: u8,
    conversion: u8,
}

impl FakeBaro {
    pub fn new() -> Self {
        let mut prom = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0];
        prom[7] |= prom_crc4(prom) as u16;
        Self {
            prom,
            alive: true,
            last: 0,
            conversion: 0,
        }
    }

    /// The chip's side of one I2C transaction.
    pub fn handle(&mut self, addr: u8, w: &[u8], r: &mut [u8]) -> bool {
        if !self.alive || addr != 0x77 {
            return false;
        }
        if let Some(&c) = w.first() {
            self.last = c;
            if c & 0xF0 == 0x40 {
                self.conversion = 1;
            }
            if c & 0xF0 == 0x50 {
                self.conversion = 2;
            }
        }
        if r.len() == 2 {
            r.copy_from_slice(&self.prom[((self.last - 0xA0) / 2) as usize].to_be_bytes());
        } else if r.len() == 3 {
            let v: u32 = if self.conversion == 1 { 9_085_466 } else { 8_569_150 };
            r.copy_from_slice(&v.to_be_bytes()[1..]);
        }
        true
    }
}

fn crc_and_compensation_match_datasheet() -> TestResult {
    ensure_eq!(
        prom_crc4([0x3132, 0x3334, 0x3536, 0x3738, 0x3940, 0x4142, 0x4344, 0x4500]),
        0xB
    );
    let c = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0];
    let (p, t) = compensate(&c, 9_085_466, 8_569_150);
    ensure_near!(t, 20.07, 1e-3);
    ensure_near!(p, 100_009.0, 0.5);
    Ok(())
}

fn samples_and_recovers_after_unplug() -> TestResult {
    let chip = RefCell::new(FakeBaro::new());
    let mut bus = FakeI2c::new(|a, w, r| chip.borrow_mut().handle(a, w, r));
    let mut baro = Ms5611::new();
    baro.configure(&Ms5611Config::default());
    baro.begin(ms(0));
    let mut samples = 0;
    for t in 0..1000 {
        baro.poll(&mut bus, ms(t));
        if baro.slot.take().is_some() {
            samples += 1;
        }
    }
    ensure!(samples > 50, "{samples} samples in 1 s");
    ensure_near!(baro.slot.latest().pressure_pa, 100_009.0, 0.5);

    chip.borrow_mut().alive = false;
    for t in 1000..1500 {
        baro.poll(&mut bus, ms(t));
    }
    baro.update_health(ms(1500));
    ensure!(!baro.health().ok(), "unplugged");

    chip.borrow_mut().alive = true;
    for t in 1500..3000 {
        baro.poll(&mut bus, ms(t));
    }
    baro.update_health(ms(3000));
    ensure!(baro.health().ok(), "plugged back in");
    Ok(())
}

fn rejects_bad_crc() -> TestResult {
    let chip = RefCell::new(FakeBaro::new());
    chip.borrow_mut().prom[7] ^= 1;
    let mut bus = FakeI2c::new(|a, w, r| chip.borrow_mut().handle(a, w, r));
    let mut baro = Ms5611::new();
    baro.configure(&Ms5611Config::default());
    baro.begin(ms(0));
    for t in 0..2000 {
        baro.poll(&mut bus, ms(t));
    }
    ensure!(baro.slot.take().is_none());
    ensure_eq!(baro.health().state(), crate::core::HealthState::Fault);
    Ok(())
}

// ---------------------------------------------------------------- on the board

/// The real MS5611 answers at 0x77, samples at its normal rate and reads a pressure
/// and temperature that make sense indoors.
fn reads_room_pressure(board: &mut Board) -> TestResult {
    let mut baro = Ms5611::new();
    baro.configure(&Ms5611Config::default());
    let mut samples = 0;
    let mut last = BaroSample::default();
    board.run_i2c(&mut baro, 500, |b| {
        if let Some(s) = b.slot.take() {
            samples += 1;
            last = s;
        }
    });
    ensure!(samples > 0, "no samples: MS5611 not answering at 0x77 (SDA 18, SCL 19, 3.3 V)?");
    ensure!(samples >= 10, "only {samples} samples in 0.5 s");
    ensure!(baro.health.ok(), "health {}", baro.health.state().as_str());
    ensure!((70_000.0..110_000.0).contains(&last.pressure_pa), "{} Pa", last.pressure_pa);
    ensure!((-10.0..60.0).contains(&last.temp_c), "{} C", last.temp_c);
    Ok(())
}

fn board_test_passes_on_a_fake_chip() -> TestResult {
    let mut chip = FakeBaro::new();
    simulate(|addr, w, r| chip.handle(addr, w, r)).run(reads_room_pressure)
}

fn conversion_wait_starts_after_command_transfer() -> TestResult {
    use core::cell::Cell;
    let clock = Cell::new(Instant::ZERO);
    let ready = Cell::new(Instant::ZERO);
    let early = Cell::new(0);
    let mut chip = FakeBaro::new();
    let mut bus = FakeI2c::new(|a, w, r| {
        if w.first().map(|c| c & 0xF0 == 0x40 || c & 0xF0 == 0x50).unwrap_or(false) {
            clock.set(clock.get() + Duration::from_us(250)); // time spent transmitting
            ready.set(clock.get() + Duration::from_us(9040));
        }
        if r.len() == 3 && clock.get() < ready.get() {
            early.set(early.get() + 1);
            return false;
        }
        chip.handle(a, w, r)
    });
    let mut dev = Ms5611::new();
    dev.begin(Instant::ZERO);
    let mut samples = 0;
    for _ in 0..50 {
        let next = dev.poll(&mut bus, clock.get());
        samples += dev.slot.take().is_some() as u32;
        clock.set(next.max(clock.get()));
    }
    ensure_eq!(early.get(), 0);
    ensure!(samples >= 5);
    Ok(())
}

fn command_and_read_have_separate_transactions() -> TestResult {
    let mut chip = FakeBaro::new();
    let mut bus = FakeI2c::new(|a, w, r| {
        if !w.is_empty() && !r.is_empty() { return false; }
        chip.handle(a, w, r)
    });
    let mut dev = Ms5611::new();
    dev.begin(ms(0));
    for t in 0..100 { dev.poll(&mut bus, ms(t)); }
    ensure!(dev.slot.take().is_some(), "use STOP between register selection and read, as in TE driver");
    Ok(())
}
