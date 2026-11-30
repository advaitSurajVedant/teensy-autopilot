//! VL53L1X time-of-flight rangefinder (ST's ULD driver via the `vl53l1x-uld`
//! crate). The driver owns the XSHUT pin: begin() holds it low, releases it, waits
//! for boot and configures continuous ranging, all without blocking. Every
//! finished measurement is logged; only valid ones (status 0) count as good samples.
//! ULD's blocking init is split into configuration, a polled calibration with a
//! 500 ms deadline, and final setup. A stuck sensor cannot monopolize the bus.

use embedded_hal::digital::OutputPin;
use embedded_hal::i2c::I2c;
use vl53l1x_uld::{DistanceMode, VL53L1X};

use crate::core::{Duration, Health, Instant};
use crate::drivers::{I2cDevice, I2cDriver, Slot};
use crate::messages::RangeSample;

#[derive(Clone, Copy, Debug)]
pub struct Vl53l1xConfig {
    pub address: i32,
    pub distance_mode: i32,
    pub budget_ms: i32,
    pub period_ms: i32,
    pub timeout_ms: i32,
}
impl Default for Vl53l1xConfig {
    fn default() -> Self {
        Self {
            address: 0x29,
            distance_mode: 2,
            budget_ms: 50,
            period_ms: 50,
            timeout_ms: 1000,
        }
    }
}
crate::impl_params!(Vl53l1xConfig {
    distance_mode: Int "range.mode" [0, 2] RESTART "0 short, 1/2 long (ULD)",
    budget_ms: Int "range.budget_ms" [20, 500] RESTART "timing budget",
    period_ms: Int "range.period_ms" [20, 1000] RESTART "measurement period",
});

/// Lets the ULD crate (embedded-hal 0.2) use an embedded-hal 1.0 I2C bus.
pub struct Eh02<'a, B>(pub &'a mut B);

impl<B: I2c> embedded_hal_02::blocking::i2c::Write for Eh02<'_, B> {
    type Error = B::Error;
    fn write(&mut self, address: u8, bytes: &[u8]) -> Result<(), Self::Error> {
        self.0.write(address, bytes)
    }
}
impl<B: I2c> embedded_hal_02::blocking::i2c::WriteRead for Eh02<'_, B> {
    type Error = B::Error;
    fn write_read(
        &mut self,
        address: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), Self::Error> {
        self.0.write_read(address, bytes, buffer)
    }
}

const RESET_HOLD: Duration = Duration::from_ms(10);
// Match the working Pololu initialization: allow boot before probing I2C.
const BOOT_SETTLE: Duration = Duration::from_ms(5);
const BOOT_TIMEOUT: Duration = Duration::from_ms(100);
const BOOT_CHECK: Duration = Duration::from_ms(2);
const CALIBRATION_TIMEOUT: Duration = Duration::from_ms(500);
const RETRY: Duration = Duration::from_ms(1000);
/// How often to ask "is a measurement ready?" while ranging.
const DATA_CHECK: Duration = Duration::from_ms(5);
const DEFAULT_ADDRESS: u8 = 0x29;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Step {
    HoldReset,
    Boot,
    Calibrating,
    Ranging,
}

pub struct Vl53l1x<P> {
    pub health: Health,
    pub slot: Slot<RangeSample>,
    config: Vl53l1xConfig,
    xshut: P,
    step: Step,
    next: Instant,
    boot_started: Instant,
    last_data: Instant,
    invalid: u32,
    address: u8,
    last_boot_status: Option<u8>,
}

crate::sensor_device_info!(Vl53l1x<P>, "range", RangeSample, 500; P);

impl<P: OutputPin> Vl53l1x<P> {
    pub fn new(xshut: P) -> Self {
        Self {
            health: Health::default(),
            slot: Slot::default(),
            config: Vl53l1xConfig::default(),
            xshut,
            step: Step::HoldReset,
            next: Instant::ZERO,
            boot_started: Instant::ZERO,
            last_data: Instant::ZERO,
            invalid: 0,
            address: DEFAULT_ADDRESS,
            last_boot_status: None,
        }
    }

    /// Stores the config; applies at the next `begin()`.
    pub fn configure(&mut self, config: &Vl53l1xConfig) {
        self.config = *config;
    }

    pub fn last_boot_status(&self) -> Option<u8> {
        self.last_boot_status
    }

    pub fn invalid_readings(&self) -> u32 {
        self.invalid
    }

    fn hold_in_reset(&mut self, now: Instant) {
        let _ = self.xshut.set_low();
        self.address = DEFAULT_ADDRESS;
        self.step = Step::HoldReset;
        self.next = now + RESET_HOLD;
    }

    fn start_calibration<B: I2c>(&mut self, bus: &mut B) -> bool {
        // ULD 2.0.1 init() busy-waits forever for data-ready. Reproduce its
        // documented register sequence, but poll calibration in our state machine.
        let mut dev = VL53L1X::new(Eh02(bus), DEFAULT_ADDRESS);
        for (reg, value) in [(0x002Du16, 0), (0x002F, 1), (0x002E, 1)] {
            if dev.write_bytes(reg.to_be_bytes(), &[value]).is_err() { return false; }
        }
        for (reg, value) in (0x30u16..0x88).zip(VL53L1X::<Eh02<B>>::DEFAULT_CONFIG) {
            if dev.write_bytes(reg.to_be_bytes(), &[value]).is_err() { return false; }
        }
        dev.start_ranging().is_ok()
    }

    fn setup<B: I2c>(&mut self, bus: &mut B) -> bool {
        let c = self.config;
        let mut dev = VL53L1X::new(Eh02(bus), DEFAULT_ADDRESS);
        let mode = if c.distance_mode == 0 {
            DistanceMode::Short
        } else {
            DistanceMode::Long
        };
        let period = c.period_ms.max(c.budget_ms) as u32;
        let ok = dev.clear_interrupt().is_ok()
            && dev.stop_ranging().is_ok()
            && dev.write_bytes([0x00, 0x08], &[0x09]).is_ok()
            && dev.write_bytes([0x00, 0x0B], &[0]).is_ok()
            && dev.set_distance_mode(mode).is_ok()
            && dev.set_timing_budget_ms(c.budget_ms as u16).is_ok()
            && dev.set_inter_measurement_period_ms(period as u16).is_ok();
        if !ok {
            return false;
        }
        if c.address as u8 != DEFAULT_ADDRESS {
            if dev.set_address(c.address as u8).is_err() {
                return false;
            }
            self.address = c.address as u8;
            dev = VL53L1X::new(Eh02(bus), self.address);
        }
        dev.start_ranging().is_ok()
    }

    fn step<B: I2c>(&mut self, bus: &mut B, now: Instant) {
        match self.step {
            Step::HoldReset => {
                let _ = self.xshut.set_high(); // release reset
                self.step = Step::Boot;
                self.boot_started = now;
                self.next = now + BOOT_SETTLE;
            }
            Step::Boot => {
                // Pololu/ST tests bit 0, not equality with 1. ULD 2.0.1's
                // is_booted() rejects a ready sensor if other status bits are set.
                let mut status = [0u8];
                let read = VL53L1X::new(Eh02(bus), DEFAULT_ADDRESS)
                    .read_bytes([0x00, 0xE5], &mut status);
                self.last_boot_status = read.is_ok().then_some(status[0]);
                let booted = read.is_ok() && status[0] & 1 != 0;
                if booted && self.start_calibration(bus) {
                    self.step = Step::Calibrating;
                    self.boot_started = now;
                    self.next = now + DATA_CHECK;
                } else if !booted && now - self.boot_started < BOOT_TIMEOUT {
                    self.next = now + BOOT_CHECK;
                } else {
                    self.health.fault();
                    self.hold_in_reset(now);
                    self.next = now + RETRY;
                }
            }
            Step::Calibrating => {
                let ready = VL53L1X::new(Eh02(bus), DEFAULT_ADDRESS).is_data_ready();
                if matches!(ready, Ok(true)) && self.setup(bus) {
                    self.step = Step::Ranging;
                    self.last_data = now;
                } else if matches!(ready, Ok(false)) && now - self.boot_started < CALIBRATION_TIMEOUT {
                    self.next = now + DATA_CHECK;
                } else {
                    self.health.fault();
                    self.hold_in_reset(now);
                    self.next = now + RETRY;
                }
            }
            Step::Ranging => {
                let mut dev = VL53L1X::new(Eh02(bus), self.address);
                match dev.is_data_ready() {
                    Ok(true) => match dev.get_result() {
                        Ok(r) => {
                            let _ = dev.clear_interrupt();
                            self.last_data = now;
                            let status = r.status as u8;
                            let sample = RangeSample {
                                t: now,
                                distance_mm: r.distance_mm,
                                status,
                            };
                            if status == 0 {
                                self.slot.publish(sample, now, &mut self.health);
                            } else {
                                self.invalid += 1;
                                self.slot.publish_invalid(sample);
                            }
                        }
                        Err(_) => {
                            self.health.error(5);
                        }
                    },
                    Ok(false) => {}
                    Err(_) => {
                        self.health.error(5);
                    }
                }
                self.next = now + DATA_CHECK;
                if now - self.last_data > Duration::from_ms_param(self.config.timeout_ms) {
                    self.health.fault();
                    self.hold_in_reset(now);
                }
            }
        }
    }
}

impl<P: OutputPin> I2cDevice for Vl53l1x<P> {
    fn address(&self) -> u8 {
        self.config.address as u8
    }

    fn begin(&mut self, now: Instant) {
        self.health.starting(now);
        self.hold_in_reset(now);
    }
}

impl<B: I2c, P: OutputPin> I2cDriver<B> for Vl53l1x<P> {
    fn poll(&mut self, bus: &mut B, now: Instant) -> Instant {
        if now >= self.next {
            self.next = now;
            self.step(bus, now);
        }
        self.next
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
