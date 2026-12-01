//! MS4525DO differential pressure (airspeed), I2C. The first `zero_samples`
//! readings after start are averaged into the zero offset (keep the pitot still),
//! unless `air.zero_pa` is set to a non-zero value.

use embedded_hal::i2c::I2c;

use crate::core::{Duration, Health, Instant, Periodic};
use crate::drivers::{I2cDevice, I2cDriver, Slot};
use crate::messages::AirspeedSample;

#[derive(Clone, Copy, Debug)]
pub struct Ms4525Config {
    pub address: i32,
    pub range_psi: f32,
    pub output_type: i32,
    pub period_ms: i32,
    pub zero_samples: i32,
    pub zero_pa: f32,
    pub reverse: i32,
    pub air_density: f32,
}
impl Default for Ms4525Config {
    fn default() -> Self {
        Self {
            address: 0x28,
            range_psi: 1.0,
            output_type: 0,
            period_ms: 20,
            zero_samples: 50,
            zero_pa: 0.0,
            reverse: 0,
            air_density: 1.225,
        }
    }
}
crate::impl_params!(Ms4525Config {
    range_psi: Float "air.range_psi" [0.1, 15] LIVE "sensor full scale, psi",
    output_type: Int "air.type" [0, 1] LIVE "0 = type A, 1 = type B",
    period_ms: Int "air.period_ms" [5, 1000] LIVE "read interval",
    zero_pa: Float "air.zero_pa" [-500, 500] LIVE "offset, 0 = auto at startup",
    reverse: Int "air.reverse" [0, 1] LIVE "1 = tubes swapped",
    air_density: Float "air.density" [0.5, 1.5] LIVE "kg/m^3 for airspeed",
});

const PA_PER_PSI: f32 = 6894.757;
const COUNTS: f32 = 16383.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Normal = 0,
    Reserved = 1,
    Stale = 2,
    Fault = 3,
}

/// Decodes the 4-byte response: (status, pressure before zeroing, temperature).
pub fn decode(b: [u8; 4], c: &Ms4525Config) -> (Status, f32, f32) {
    let status = match b[0] >> 6 {
        0 => Status::Normal,
        1 => Status::Reserved,
        2 => Status::Stale,
        _ => Status::Fault,
    };
    let bridge = (((b[0] & 0x3F) as u16) << 8 | b[1] as u16) as f32;
    let temp = ((b[2] as u16) << 3 | (b[3] >> 5) as u16) as f32;
    let (low, span) = if c.output_type == 1 {
        (0.05, 0.90)
    } else {
        (0.10, 0.80)
    };
    let p_min = -c.range_psi * PA_PER_PSI;
    let p_max = c.range_psi * PA_PER_PSI;
    let mut pa = (bridge - low * COUNTS) * (p_max - p_min) / (span * COUNTS) + p_min;
    if c.reverse != 0 {
        pa = -pa;
    }
    (status, pa, temp * 200.0 / 2047.0 - 50.0)
}

pub fn airspeed_from_pressure(diff_pa: f32, density: f32) -> f32 {
    if diff_pa <= 0.0 || density <= 0.0 {
        0.0
    } else {
        libm::sqrtf(2.0 * diff_pa / density)
    }
}

#[derive(Default)]
pub struct Ms4525do {
    pub health: Health,
    pub slot: Slot<AirspeedSample>,
    config: Ms4525Config,
    timer: Periodic,
    zero_count: i32,
    zero_sum: f64,
    zero_pa: f32,
}

crate::sensor_device_info!(Ms4525do, "airspeed", AirspeedSample, 200);

impl Ms4525do {
    pub fn new() -> Self {
        Self::default()
    }

    /// Stores the config (all settings apply right away).
    pub fn configure(&mut self, config: &Ms4525Config) {
        let recalibrate = self.config.range_psi != config.range_psi
            || self.config.output_type != config.output_type
            || self.config.reverse != config.reverse
            || self.config.zero_pa != config.zero_pa
            || self.config.zero_samples != config.zero_samples;
        if recalibrate {
            self.zero_count = 0;
            self.zero_sum = 0.0;
            self.zero_pa = config.zero_pa;
            self.slot = Slot::default();
            self.health = Health::default();
        }
        self.config = *config;
        self.timer
            .set_period(Duration::from_ms_param(config.period_ms));
    }

    /// The offset in use (measured at startup unless configured).
    pub fn zero_offset(&self) -> f32 {
        self.zero_pa
    }

    pub fn zeroed(&self) -> bool {
        self.zero_pa != 0.0 || self.zero_count >= self.config.zero_samples
    }

    fn read<B: I2c>(&mut self, bus: &mut B, now: Instant) {
        let config = self.config;
        let config = &config;
        let mut b = [0u8; 4];
        if bus.read(config.address as u8, &mut b).is_err() {
            self.health.error(5);
            return;
        }
        let (status, pa, temp_c) = decode(b, config);
        match status {
            Status::Stale => return, // no new measurement yet
            Status::Normal => {}
            _ => {
                self.health.error(5);
                return;
            }
        }
        if config.zero_pa != 0.0 {
            self.zero_pa = config.zero_pa;
        } else if self.zero_count < config.zero_samples {
            self.zero_sum += pa as f64;
            self.zero_count += 1;
            if self.zero_count == config.zero_samples {
                self.zero_pa = (self.zero_sum / self.zero_count as f64) as f32;
            }
            return;
        }
        let diff_pa = pa - self.zero_pa;
        let sample = AirspeedSample {
            t: now,
            diff_pa,
            temp_c,
            airspeed_mps: airspeed_from_pressure(diff_pa, config.air_density),
        };
        self.slot.publish(sample, now, &mut self.health);
    }
}

impl I2cDevice for Ms4525do {
    fn address(&self) -> u8 {
        self.config.address as u8
    }

    fn begin(&mut self, now: Instant) {
        self.health.starting(now);
        self.timer = Periodic::new(Duration::from_ms_param(self.config.period_ms));
        self.zero_count = 0;
        self.zero_sum = 0.0;
        self.zero_pa = self.config.zero_pa;
    }
}

impl<B: I2c> I2cDriver<B> for Ms4525do {
    fn poll(&mut self, bus: &mut B, now: Instant) -> Instant {
        if self.timer.ready(now) {
            self.read(bus, now);
        }
        self.timer.next_due(now)
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
