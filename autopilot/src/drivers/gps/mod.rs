//! Adafruit Mini GPS (PA1010D, MediaTek), NMEA on a UART.
//!
//! begin() asks for RMC + GGA only at `rate_hz`; if `baud_target` differs from
//! the power-on baud (9600) the module is told to switch and we follow. If no valid
//! sentence arrives for 3 s the driver alternates between the two bauds and
//! re-sends the setup, so a power-cycled GPS recovers by itself.

pub mod nmea;

use core::fmt::Write;

use crate::core::{Duration, Health, Instant};
use crate::drivers::{ByteStream, Slot};
use crate::messages::GpsSample;
use nmea::{NmeaParser, Sentence};

#[derive(Clone, Copy, Debug)]
pub struct GpsConfig {
    pub baud_default: i32,
    pub baud_target: i32,
    pub rate_hz: i32,
    pub max_bytes_per_poll: i32,
}
impl Default for GpsConfig {
    fn default() -> Self {
        Self {
            baud_default: 9600,
            baud_target: 9600,
            rate_hz: 5,
            max_bytes_per_poll: 256,
        }
    }
}
crate::impl_params!(GpsConfig {
    baud_target: Int "gps.baud" [9600, 115200] RESTART "UART baud to run at",
    rate_hz: Int "gps.rate_hz" [1, 10] RESTART "fixes per second",
});

const SILENCE_TIMEOUT: Duration = Duration::from_ms(3000);
const BAUD_SWITCH_DELAY: Duration = Duration::from_ms(100);

#[derive(Default)]
pub struct Gps {
    pub health: Health,
    pub slot: Slot<GpsSample>,
    config: GpsConfig,
    parser: NmeaParser,
    baud: u32,
    last_sentence: Instant,
    switch_at: Instant,
    switch_pending: bool,
    last_published_time: Option<u32>,
}

crate::sensor_device_info!(Gps, "gps", GpsSample, 2000);

impl Gps {
    pub fn new() -> Self {
        Self::default()
    }

    /// Stores the config; applies at the next `begin()`.
    pub fn configure(&mut self, config: &GpsConfig) {
        self.config = *config;
    }

    pub fn parser(&self) -> &NmeaParser {
        &self.parser
    }
    pub fn current_baud(&self) -> u32 {
        self.baud
    }

    fn send<U: ByteStream>(uart: &mut U, body: &str) {
        let line = nmea::make_command(body);
        uart.write(line.as_bytes());
    }

    fn configure_module<U: ByteStream>(&mut self, uart: &mut U, now: Instant) {
        let config = self.config;
        Self::send(uart, "PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0"); // RMC + GGA only
        let rate = config.rate_hz.clamp(1, 10);
        let mut body: heapless::String<32> = heapless::String::new();
        let _ = write!(body, "PMTK220,{}", 1000 / rate);
        Self::send(uart, &body);
        if config.baud_target as u32 != self.baud {
            body.clear();
            let _ = write!(body, "PMTK251,{}", config.baud_target);
            Self::send(uart, &body);
            self.switch_pending = true;
            self.switch_at = now + BAUD_SWITCH_DELAY;
        }
    }

    pub fn begin<U: ByteStream>(&mut self, uart: &mut U, now: Instant) {
        self.health.starting(now);
        // Restarting the driver does not power-cycle the module. Send any baud
        // change at its current speed; otherwise returning from 57600 to 9600
        // leaves both recovery candidates at 9600 while the GPS stays at 57600.
        if self.baud == 0 {
            self.baud = self.config.baud_default as u32;
        }
        uart.set_baud(self.baud);
        self.last_sentence = now;
        self.switch_pending = false;
        self.configure_module(uart, now);
    }

    pub fn poll<U: ByteStream>(&mut self, uart: &mut U, now: Instant) {
        let config = self.config;
        if self.switch_pending && now >= self.switch_at {
            self.switch_pending = false;
            self.baud = config.baud_target as u32;
            uart.set_baud(self.baud);
            self.configure_module(uart, now);
            self.last_sentence = now;
        }

        for _ in 0..config.max_bytes_per_poll {
            let Some(c) = uart.read_byte() else { break };
            let Some(sentence) = self.parser.feed(c) else {
                continue;
            };
            self.last_sentence = now;
            if sentence != Sentence::Rmc {
                continue;
            }
            // One sample per fix epoch, on RMC (MediaTek sends GGA first).
            let f = *self.parser.fix();
            // Without satellites some modules send RMC with an empty time field (0):
            // publish every one then, so the rate still shows the module is alive.
            if f.rmc_time != 0 && self.last_published_time == Some(f.rmc_time) {
                continue;
            }
            self.last_published_time = Some(f.rmc_time);
            let same_epoch = f.gga_time == f.rmc_time;
            let sample = GpsSample {
                t: now,
                fix: match (f.rmc_valid, same_epoch) {
                    (true, true) => f.quality,
                    (true, false) => 1,
                    _ => 0,
                },
                satellites: if same_epoch { f.satellites } else { 0 },
                lat_deg: f.lat_deg,
                lon_deg: f.lon_deg,
                alt_m: f.alt_m,
                speed_mps: f.speed_mps,
                course_deg: f.course_deg,
                hdop: if same_epoch { f.hdop } else { 99.0 },
            };
            self.slot.publish(sample, now, &mut self.health);
        }

        if now - self.last_sentence > SILENCE_TIMEOUT {
            self.health.error(1);
            self.baud = if self.baud == config.baud_default as u32 {
                config.baud_target as u32
            } else {
                config.baud_default as u32
            };
            uart.set_baud(self.baud);
            self.switch_pending = false;
            self.configure_module(uart, now);
            self.last_sentence = now;
        }
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
