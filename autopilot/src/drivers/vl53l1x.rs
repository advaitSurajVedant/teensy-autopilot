//! VL53L1X time-of-flight rangefinder (ST's ULD driver via the `vl53l1x-uld`
//! crate) with XSHUT on a GPIO. begin() holds XSHUT low, releases it, waits for
//! boot and configures continuous ranging, all without blocking. Every finished
//! measurement is logged; only valid ones (status 0) count as good samples.

use embedded_hal::digital::OutputPin;
use embedded_hal::i2c::I2c;
use vl53l1x_uld::{DistanceMode, IOVoltage, VL53L1X};

use crate::core::{elapsed, time_reached, Health};
use crate::drivers::Slot;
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
    distance_mode: Int "range.mode" [0, 2] RESTART "0 short, 1 medium, 2 long",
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

const RESET_HOLD_MS: u32 = 10;
const BOOT_TIMEOUT_MS: u32 = 100;
const RETRY_MS: u32 = 1000;
const DEFAULT_ADDRESS: u8 = 0x29;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Step {
    HoldReset,
    Boot,
    Ranging,
}

pub struct Vl53l1x {
    pub health: Health,
    pub slot: Slot<RangeSample>,
    step: Step,
    next_ms: u32,
    boot_started_ms: u32,
    last_data_ms: u32,
    invalid: u32,
    address: u8,
}

crate::sensor_device_info!(Vl53l1x, "range", RangeSample, 500);

impl Default for Vl53l1x {
    fn default() -> Self {
        Self::new()
    }
}

impl Vl53l1x {
    pub fn new() -> Self {
        Self {
            health: Health::default(),
            slot: Slot::default(),
            step: Step::HoldReset,
            next_ms: 0,
            boot_started_ms: 0,
            last_data_ms: 0,
            invalid: 0,
            address: DEFAULT_ADDRESS,
        }
    }

    pub fn invalid_readings(&self) -> u32 {
        self.invalid
    }

    pub fn begin<P: OutputPin>(&mut self, xshut: &mut P, now: u32) {
        self.health.starting(now);
        let _ = xshut.set_low(); // hold in reset
        self.address = DEFAULT_ADDRESS;
        self.step = Step::HoldReset;
        self.next_ms = now.wrapping_add(RESET_HOLD_MS);
    }

    fn configure<B: I2c>(&mut self, bus: &mut B, c: &Vl53l1xConfig) -> bool {
        let mut dev = VL53L1X::new(Eh02(bus), DEFAULT_ADDRESS);
        let mode = if c.distance_mode == 0 {
            DistanceMode::Short
        } else {
            DistanceMode::Long
        };
        let period = c.period_ms.max(c.budget_ms) as u32;
        let ok = dev.init(IOVoltage::Volt2_8).is_ok()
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

    pub fn poll<B: I2c, P: OutputPin>(
        &mut self,
        bus: &mut B,
        xshut: &mut P,
        config: &Vl53l1xConfig,
        now: u32,
    ) {
        if !time_reached(now, self.next_ms) {
            return;
        }
        match self.step {
            Step::HoldReset => {
                let _ = xshut.set_high(); // release reset
                self.step = Step::Boot;
                self.boot_started_ms = now;
            }
            Step::Boot => {
                let booted = VL53L1X::new(Eh02(bus), DEFAULT_ADDRESS)
                    .is_booted()
                    .unwrap_or(false);
                if booted && self.configure(bus, config) {
                    self.step = Step::Ranging;
                    self.last_data_ms = now;
                } else if !booted && elapsed(now, self.boot_started_ms) < BOOT_TIMEOUT_MS {
                    self.next_ms = now.wrapping_add(2);
                } else {
                    self.health.fault();
                    self.begin(xshut, now);
                    self.next_ms = now.wrapping_add(RETRY_MS);
                }
            }
            Step::Ranging => {
                let mut dev = VL53L1X::new(Eh02(bus), self.address);
                match dev.is_data_ready() {
                    Ok(true) => match dev.get_result() {
                        Ok(r) => {
                            let _ = dev.clear_interrupt();
                            self.last_data_ms = now;
                            let status = r.status as u8;
                            let sample = RangeSample {
                                t_ms: now,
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
                if elapsed(now, self.last_data_ms) > config.timeout_ms as u32 {
                    self.health.fault();
                    self.begin(xshut, now);
                }
            }
        }
    }
}
