//! What an on_board test gets: the Teensy's real sensor bus, UARTs and pins.
//!
//! The selftest firmware (`firmware/src/bin/selftest.rs`) builds a [`Board`] from the
//! real hardware. On the PC, [`simulate`] builds one from fake chips, so an on_board
//! test can be checked before it ever meets a sensor.
//!
//! ```ignore
//! fn reads_room_pressure(board: &mut Board) -> TestResult {
//!     let mut baro = Ms5611::new();
//!     let mut samples = 0;
//!     board.run_i2c(&mut baro, 500, |b| samples += b.slot.take().is_some() as u32);
//!     ensure!(samples >= 10, "{samples} samples: is the MS5611 plugged in (0x77)?");
//!     Ok(())
//! }
//! ```

use core::cell::Cell;
use core::convert::Infallible;

use embedded_hal::digital::OutputPin;
use embedded_hal::i2c::I2c;

use super::fakes::{FakeI2c, FakePin, FakeUart};
use super::TestResult;
use crate::core::{Duration, Instant};
use crate::drivers::{ByteStream, I2cDriver};

/// One I2C transfer: `(address, bytes to write, buffer to read into) -> acked?`.
/// Either slice may be empty.
pub type Transfer<'a> = &'a mut dyn FnMut(u8, &[u8], &mut [u8]) -> bool;

/// The sensor I2C bus as drivers see it (an `embedded_hal` I2C bus).
pub type BoardI2c<'a> = FakeI2c<Transfer<'a>>;

/// The hardware an on_board test can use (V0 wiring, see `firmware/src/board.rs`).
pub struct Board<'a> {
    /// Sensor bus, LPI2C1 (pins 18 SDA, 19 SCL).
    pub i2c: BoardI2c<'a>,
    /// GPS UART, Serial2 (pins 7 RX, 8 TX).
    pub gps: &'a mut dyn ByteStream,
    /// ELRS receiver UART, Serial1 (pins 0 RX, 1 TX).
    pub radio: &'a mut dyn ByteStream,
    /// Rangefinder XSHUT (pin 32).
    pub xshut: &'a mut dyn OutputPin<Error = Infallible>,
    /// Microseconds since boot.
    pub now: &'a dyn Fn() -> Instant,
}

impl<'a> Board<'a> {
    pub fn new(
        i2c: Transfer<'a>,
        gps: &'a mut dyn ByteStream,
        radio: &'a mut dyn ByteStream,
        xshut: &'a mut dyn OutputPin<Error = Infallible>,
        now: &'a dyn Fn() -> Instant,
    ) -> Self {
        Self {
            i2c: FakeI2c::new(i2c),
            gps,
            radio,
            xshut,
            now,
        }
    }

    /// Runs an I2C driver on the real bus for `ms` milliseconds, the same way the
    /// flight firmware's I2C manager does: `begin`, then `poll` whenever it asks,
    /// with its health updated after each poll. `each` sees the driver after every
    /// poll (take samples from it there).
    pub fn run_i2c<D: I2cDriver<BoardI2c<'a>>>(&mut self, dev: &mut D, ms: u64, each: impl FnMut(&mut D)) {
        run_i2c(&mut self.i2c, self.now, dev, ms, each);
    }

    /// Calls `step(now)` until it returns true or `ms` milliseconds pass.
    /// Returns whether `step` finished in time.
    pub fn poll_for(&mut self, ms: u64, mut step: impl FnMut(&mut Self, Instant) -> bool) -> bool {
        let end = (self.now)() + Duration::from_ms(ms);
        loop {
            let now = (self.now)();
            if now >= end {
                return false;
            }
            if step(self, now) {
                return true;
            }
        }
    }
}

/// [`Board::run_i2c`] for a driver that also borrows part of the board (the
/// rangefinder holds `board.xshut`): pass the bus and clock separately.
pub fn run_i2c<B: I2c, D: I2cDriver<B>>(
    bus: &mut B,
    now: &dyn Fn() -> Instant,
    dev: &mut D,
    ms: u64,
    mut each: impl FnMut(&mut D),
) {
    let start = now();
    let end = start + Duration::from_ms(ms);
    dev.begin(start);
    let mut next = start;
    loop {
        let t = now();
        if t >= end {
            break;
        }
        if t >= next {
            next = dev.poll(bus, t);
            dev.update_health(t);
            each(dev);
        }
    }
}

/// Fake hardware for trying an on_board test on the PC. Fill in what the test
/// needs, then [`SimBoard::run`] it.
pub struct SimBoard<F: FnMut(u8, &[u8], &mut [u8]) -> bool> {
    /// The chips on the I2C bus (same closure shape as [`FakeI2c`]).
    pub chips: F,
    /// What the GPS module sends (feed it before running).
    pub gps: FakeUart,
    /// What the radio receiver sends.
    pub radio: FakeUart,
    /// The XSHUT pin's level (true = high).
    pub xshut: Cell<bool>,
}

/// Starts a simulated board whose I2C bus answers with `chips`.
///
/// ```ignore
/// let mut chip = FakeBaro::new();
/// simulate(|addr, w, r| chip.handle(addr, w, r)).run(reads_room_pressure)
/// ```
pub fn simulate<F: FnMut(u8, &[u8], &mut [u8]) -> bool>(chips: F) -> SimBoard<F> {
    SimBoard {
        chips,
        gps: FakeUart::new(),
        radio: FakeUart::new(),
        xshut: Cell::new(false),
    }
}

impl<F: FnMut(u8, &[u8], &mut [u8]) -> bool> SimBoard<F> {
    /// Runs one on_board test against the fakes.
    pub fn run(&mut self, test: fn(&mut Board<'_>) -> TestResult) -> TestResult {
        // Each run owns its clock: parallel or nested tests must not reset or
        // advance another board's time. Every read advances by 50 microseconds.
        let sim_us = Cell::new(0u64);
        let sim_now = || {
            let now = sim_us.get();
            sim_us.set(now + 50);
            Instant::from_us(now)
        };
        let mut pin = FakePin(&self.xshut);
        let mut board = Board::new(
            &mut self.chips,
            &mut self.gps,
            &mut self.radio,
            &mut pin,
            &sim_now,
        );
        test(&mut board)
    }
}
