//! MS5611 barometer (GY-63), I2C. Non-blocking: a conversion is started on one
//! `poll()` and read on a later one.
//! reset -> PROM (CRC checked) -> [temperature] -> pressure -> publish -> ...

use embedded_hal::i2c::I2c;

use crate::core::{Duration, Health, Instant};
use crate::drivers::{I2cDevice, I2cDriver, Slot};
use crate::messages::BaroSample;

#[derive(Clone, Copy, Debug)]
pub struct Ms5611Config {
    pub address: i32,
    pub osr: i32,
    pub temp_every: i32,
}
impl Default for Ms5611Config {
    fn default() -> Self {
        Self {
            address: 0x77,
            osr: 4096,
            temp_every: 5,
        }
    }
}
crate::impl_params!(Ms5611Config {
    osr: Int "baro.osr" [256, 4096] RESTART "oversampling 256..4096",
    temp_every: Int "baro.temp_every" [1, 100] LIVE "pressure samples per temperature",
});

const RESET: u8 = 0x1E;
const READ_ADC: u8 = 0x00;
const READ_PROM: u8 = 0xA0;
const CONVERT_D1: u8 = 0x40;
const CONVERT_D2: u8 = 0x50;
const RESET_WAIT: Duration = Duration::from_ms(3);
const RETRY: Duration = Duration::from_ms(500);

/// AN520 CRC-4 over the PROM, CRC nibble zeroed.
pub fn prom_crc4(mut prom: [u16; 8]) -> u8 {
    let mut rem: u16 = 0;
    prom[7] &= 0xFF00;
    for i in 0..16 {
        rem ^= if i % 2 == 1 {
            prom[i / 2] & 0x00FF
        } else {
            prom[i / 2] >> 8
        };
        for _ in 0..8 {
            rem = if rem & 0x8000 != 0 {
                (rem << 1) ^ 0x3000
            } else {
                rem << 1
            };
        }
    }
    ((rem >> 12) & 0x0F) as u8
}

/// Datasheet compensation including the second-order correction below 20 C.
pub fn compensate(c: &[u16; 8], d1: u32, d2: u32) -> (f32, f32) {
    let dt = d2 as i64 - (c[5] as i64) * 256;
    let mut temp = 2000 + dt * c[6] as i64 / 8_388_608;
    let mut off = (c[2] as i64) * 65536 + (c[4] as i64) * dt / 128;
    let mut sens = (c[1] as i64) * 32768 + (c[3] as i64) * dt / 256;
    if temp < 2000 {
        let t2 = dt * dt / 2_147_483_648;
        let low = (temp - 2000) * (temp - 2000);
        let mut off2 = 5 * low / 2;
        let mut sens2 = 5 * low / 4;
        if temp < -1500 {
            let very_low = (temp + 1500) * (temp + 1500);
            off2 += 7 * very_low;
            sens2 += 11 * very_low / 2;
        }
        temp -= t2;
        off -= off2;
        sens -= sens2;
    }
    let pressure = ((d1 as i64) * sens / 2_097_152 - off) / 32768;
    (pressure as f32, temp as f32 / 100.0)
}

/// Command offset and conversion time (datasheet max) for an oversampling ratio.
pub fn osr_settings(osr: i32) -> Option<(u8, Duration)> {
    let us = |v| Duration::from_us(v);
    match osr {
        256 => Some((0, us(600))),
        512 => Some((2, us(1170))),
        1024 => Some((4, us(2280))),
        2048 => Some((6, us(4540))),
        4096 => Some((8, us(9040))),
        _ => None,
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Step {
    Reset,
    ReadProm,
    StartTemperature,
    WaitTemperature,
    ReadTemperature,
    StartPressure,
    WaitPressure,
    ReadPressure,
}

pub struct Ms5611 {
    pub health: Health,
    pub slot: Slot<BaroSample>,
    config: Ms5611Config,
    step: Step,
    next: Instant,
    prom: [u16; 8],
    d2: u32,
    pressure_count: i32,
    osr_offset: u8,
    conversion: Duration,
}

crate::sensor_device_info!(Ms5611, "baro", BaroSample, 200);

impl Default for Ms5611 {
    fn default() -> Self {
        Self::new()
    }
}

impl Ms5611 {
    pub fn new() -> Self {
        Self {
            health: Health::default(),
            slot: Slot::default(),
            config: Ms5611Config::default(),
            step: Step::Reset,
            next: Instant::ZERO,
            prom: [0; 8],
            d2: 0,
            pressure_count: 0,
            osr_offset: 8,
            conversion: Duration::from_us(9040),
        }
    }

    /// Stores the config. `osr` applies at the next `begin()`.
    pub fn configure(&mut self, config: &Ms5611Config) {
        self.config = *config;
    }

    fn wait(&mut self, now: Instant, d: Duration) {
        self.next = now + d;
    }

    fn fail(&mut self, now: Instant) {
        if self.health.error(5) {
            self.step = Step::Reset;
            self.wait(now, RETRY);
        } else {
            self.step = Step::StartTemperature;
            self.wait(now, Duration::from_ms(1));
        }
    }

    fn give_up(&mut self, now: Instant) {
        self.health.fault();
        self.step = Step::Reset;
        self.wait(now, RETRY);
    }

    fn read_adc<B: I2c>(&self, bus: &mut B) -> Option<u32> {
        let mut raw = [0u8; 3];
        // Match the TE reference driver: STOP after selecting the ADC, then read.
        bus.write(self.config.address as u8, &[READ_ADC]).ok()?;
        bus.read(self.config.address as u8, &mut raw).ok()?;
        let v = (raw[0] as u32) << 16 | (raw[1] as u32) << 8 | raw[2] as u32;
        (v != 0).then_some(v)
    }

    fn step<B: I2c>(&mut self, bus: &mut B, now: Instant) {
        let a = self.config.address as u8;
        match self.step {
            Step::Reset => {
                if bus.write(a, &[RESET]).is_err() {
                    return self.give_up(now);
                }
                self.step = Step::ReadProm;
                self.wait(now, RESET_WAIT);
            }
            Step::ReadProm => {
                for i in 0..8 {
                    let mut raw = [0u8; 2];
                    if bus.write(a, &[READ_PROM + 2 * i as u8]).is_err()
                        || bus.read(a, &mut raw).is_err()
                    {
                        return self.give_up(now);
                    }
                    self.prom[i] = u16::from_be_bytes(raw);
                }
                let blank = self.prom[1] == 0 || self.prom[1] == 0xFFFF;
                if blank || prom_crc4(self.prom) != (self.prom[7] & 0x0F) as u8 {
                    return self.give_up(now); // wrong chip, wiring, or corrupt PROM
                }
                self.step = Step::StartTemperature;
            }
            Step::StartTemperature => {
                if bus.write(a, &[CONVERT_D2 + self.osr_offset]).is_err() {
                    return self.fail(now);
                }
                self.step = Step::WaitTemperature;
            }
            Step::WaitTemperature => {
                // poll(now) timestamps precede the blocking I2C write. Start
                // conversion timing on the next poll, after that write finished.
                self.step = Step::ReadTemperature;
                self.wait(now, self.conversion);
            }
            Step::ReadTemperature => match self.read_adc(bus) {
                Some(v) => {
                    self.d2 = v;
                    self.pressure_count = 0;
                    self.step = Step::StartPressure;
                }
                None => self.fail(now),
            },
            Step::StartPressure => {
                if bus.write(a, &[CONVERT_D1 + self.osr_offset]).is_err() {
                    return self.fail(now);
                }
                self.step = Step::WaitPressure;
            }
            Step::WaitPressure => {
                self.step = Step::ReadPressure;
                self.wait(now, self.conversion);
            }
            Step::ReadPressure => match self.read_adc(bus) {
                Some(d1) => {
                    let (pressure_pa, temp_c) = compensate(&self.prom, d1, self.d2);
                    self.slot.publish(
                        BaroSample {
                            t: now,
                            pressure_pa,
                            temp_c,
                        },
                        now,
                        &mut self.health,
                    );
                    self.pressure_count += 1;
                    self.step = if self.pressure_count >= self.config.temp_every {
                        Step::StartTemperature
                    } else {
                        Step::StartPressure
                    };
                }
                None => self.fail(now),
            },
        }
    }
}

impl I2cDevice for Ms5611 {
    fn address(&self) -> u8 {
        self.config.address as u8
    }

    fn begin(&mut self, now: Instant) {
        let (offset, wait) = osr_settings(self.config.osr).unwrap_or((8, Duration::from_us(9040)));
        self.osr_offset = offset;
        self.conversion = wait;
        self.health.starting(now);
        self.step = Step::Reset;
        self.next = now;
    }
}

impl<B: I2c> I2cDriver<B> for Ms5611 {
    fn poll(&mut self, bus: &mut B, now: Instant) -> Instant {
        if now >= self.next {
            self.next = now; // steps that don't wait run again right away
            self.step(bus, now);
        }
        self.next
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
