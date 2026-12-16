//! BNO085 AHRS over I2C, speaking the SH-2 / SHTP protocol directly.
//!
//! Two reports are enabled: rotation vector (or game rotation vector, no
//! magnetometer) for the quaternion, and calibrated gyroscope for body rates.
//! One [`ImuSample`] is published per rotation report, carrying the latest gyro.
//! Sequence: soft reset -> wait for boot -> enable reports -> read reports.
//! If the sensor reports a reset, reports are re-enabled; if it is silent for
//! `timeout_ms`, it is reset again.
//!
//! SHTP packets: 4-byte header {len lo, len hi (bit 15 = continuation), channel, seq}.
//! Over I2C a read always starts at the header, so we read the header first to
//! learn the length, then consume the payload in 28-byte chunks (each I2C read
//! repeats a 4-byte header). Drain oversized boot advertisements completely.

pub mod shtp;

use embedded_hal::i2c::I2c;

use crate::core::{Duration, Health, Instant};
use crate::drivers::{I2cDevice, I2cDriver, Slot};
use crate::messages::ImuSample;
use shtp::{Report, CHANNEL_CONTROL, CHANNEL_EXECUTABLE, CHANNEL_REPORTS, MAX_READ};

#[derive(Clone, Copy, Debug)]
pub struct Bno085Config {
    pub address: i32,
    pub rate_hz: i32,
    pub game_rotation: i32,
    pub timeout_ms: i32,
}
impl Default for Bno085Config {
    fn default() -> Self {
        Self {
            address: 0x4A,
            rate_hz: 100,
            game_rotation: 0,
            timeout_ms: 1000,
        }
    }
}
crate::impl_params!(Bno085Config {
    rate_hz: Int "imu.rate_hz" [1, 400] RESTART "report rate",
    game_rotation: Int "imu.game_rot" [0, 1] RESTART "1 = no magnetometer",
    timeout_ms: Int "imu.timeout_ms" [100, 10000] LIVE "re-init when silent",
});

const BOOT_WAIT: Duration = Duration::from_ms(300);
const RETRY: Duration = Duration::from_ms(1000);

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Step {
    Reset,
    Boot,
    Configure,
    Running,
}

pub struct Bno085 {
    pub health: Health,
    pub slot: Slot<ImuSample>,
    config: Bno085Config,
    step: Step,
    next: Instant,
    last_report: Instant,
    seq: [u8; 6],
    gyro: [f32; 3],
    resets: u32,
}

crate::sensor_device_info!(Bno085, "imu", ImuSample, 100);

impl Default for Bno085 {
    fn default() -> Self {
        Self::new()
    }
}

impl Bno085 {
    pub fn new() -> Self {
        Self {
            health: Health::default(),
            slot: Slot::default(),
            config: Bno085Config::default(),
            step: Step::Reset,
            next: Instant::ZERO,
            last_report: Instant::ZERO,
            seq: [0; 6],
            gyro: [0.0; 3],
            resets: 0,
        }
    }

    /// Stores the config. `rate_hz` / `game_rot` apply at the next `begin()`
    /// (or right away if the sensor is running: reports are re-enabled).
    pub fn configure(&mut self, config: &Bno085Config) {
        self.config = *config;
    }

    fn address(&self) -> u8 {
        self.config.address as u8
    }

    fn report_interval(&self) -> Duration {
        Duration::from_hz(self.config.rate_hz.max(1))
    }

    pub fn resets_seen(&self) -> u32 {
        self.resets
    }

    fn send<B: I2c>(&mut self, bus: &mut B, channel: u8, payload: &[u8]) -> bool {
        let mut packet = [0u8; 4 + 17];
        let len = 4 + payload.len();
        packet[..4].copy_from_slice(&shtp::header(
            len as u16,
            channel,
            self.seq[channel as usize],
        ));
        packet[4..len].copy_from_slice(payload);
        self.seq[channel as usize] = self.seq[channel as usize].wrapping_add(1);
        bus.write(self.address(), &packet[..len]).is_ok()
    }

    fn enable_reports<B: I2c>(&mut self, bus: &mut B) -> bool {
        let interval_us = self.report_interval().as_us() as u32;
        let rotation = if self.config.game_rotation != 0 {
            shtp::GAME_ROTATION_VECTOR
        } else {
            shtp::ROTATION_VECTOR
        };
        let inactive = if self.config.game_rotation != 0 {
            shtp::ROTATION_VECTOR
        } else {
            shtp::GAME_ROTATION_VECTOR
        };
        // SH-2 keeps enabled reports alive across configuration changes.
        self.send(bus, CHANNEL_CONTROL, &shtp::set_feature(inactive, 0)) && self.send(
            bus,
            CHANNEL_CONTROL,
            &shtp::set_feature(rotation, interval_us),
        ) && self.send(
            bus,
            CHANNEL_CONTROL,
            &shtp::set_feature(shtp::GYROSCOPE_CALIBRATED, interval_us),
        )
    }

    /// Reads one packet into `buf`; returns (channel, payload length) or None if nothing waiting.
    fn read_packet<B: I2c>(
        &mut self,
        bus: &mut B,
        buf: &mut [u8; MAX_READ],
    ) -> Result<Option<(u8, usize)>, ()> {
        let mut header = [0u8; 4];
        bus.read(self.address(), &mut header).map_err(|_| ())?;
        let (len, continuation, channel) = shtp::parse_header(&header);
        if len <= 4 {
            return Ok(None);
        }
        // Bound work even if a corrupted header claims a huge packet. The real
        // boot advertisement is 276 bytes, larger than our report buffer.
        if len > 1024 {
            return Err(());
        }
        let mut remaining = len - 4;
        let mut offset = 4;
        buf[..4].copy_from_slice(&header);
        while remaining > 0 {
            let count = remaining.min(28);
            let mut chunk = [0u8; 32];
            bus.read(self.address(), &mut chunk[..count + 4]).map_err(|_| ())?;
            if len <= MAX_READ {
                buf[offset..offset + count].copy_from_slice(&chunk[4..4 + count]);
            }
            offset += count;
            remaining -= count;
        }
        if continuation || len > MAX_READ {
            return Ok(Some((0xFF, 0))); // part of a big packet we don't need (e.g. advertisement)
        }
        Ok(Some((channel, len - 4)))
    }

    fn retry_later(&mut self, now: Instant) {
        self.health.fault();
        self.step = Step::Reset;
        self.next = now + RETRY;
    }

    fn step<B: I2c>(&mut self, bus: &mut B, now: Instant) {
        match self.step {
            Step::Reset => {
                if self.send(bus, CHANNEL_EXECUTABLE, &[shtp::EXEC_RESET]) {
                    self.step = Step::Boot;
                    self.next = now + BOOT_WAIT;
                } else {
                    self.retry_later(now);
                }
            }
            Step::Boot => {
                // Drain the boot messages (advertisement, reset complete...).
                let mut buf = [0u8; MAX_READ];
                for _ in 0..8 {
                    match self.read_packet(bus, &mut buf) {
                        Ok(Some(_)) => continue,
                        Ok(None) => break,
                        Err(()) => return self.retry_later(now),
                    }
                }
                self.step = Step::Configure;
            }
            Step::Configure => {
                if self.enable_reports(bus) {
                    self.step = Step::Running;
                    self.last_report = now;
                } else {
                    self.retry_later(now);
                }
            }
            Step::Running => self.run(bus, now),
        }
    }

    fn run<B: I2c>(&mut self, bus: &mut B, now: Instant) {
        let mut buf = [0u8; MAX_READ];
        for _ in 0..4 {
            match self.read_packet(bus, &mut buf) {
                Ok(None) => break,
                Err(()) => {
                    if self.health.error(10) {
                        self.step = Step::Reset;
                    }
                    break;
                }
                Ok(Some((channel, len))) => {
                    let payload = &buf[4..4 + len];
                    if channel == CHANNEL_EXECUTABLE
                        && payload.first() == Some(&shtp::EXEC_RESET_COMPLETE)
                    {
                        self.resets += 1; // the sensor rebooted: its reports are off again
                        self.step = Step::Configure;
                        return;
                    }
                    if channel == CHANNEL_REPORTS {
                        self.handle_reports(payload, now);
                    }
                }
            }
        }
        if now - self.last_report > Duration::from_ms_param(self.config.timeout_ms) {
            self.health.fault();
            self.step = Step::Reset;
        }
        // Check for reports a few times per report interval.
        self.next = now + Duration::from_us((self.report_interval().as_us() / 4).max(1000));
    }

    fn handle_reports(&mut self, payload: &[u8], now: Instant) {
        for report in shtp::Reports::new(payload) {
            match report {
                Report::Gyro { x, y, z } => self.gyro = [x, y, z],
                Report::Rotation { w, x, y, z, status, game } => {
                    if game != (self.config.game_rotation != 0) {
                        continue; // old-mode samples may already be queued
                    }
                    let norm2 = w * w + x * x + y * y + z * z;
                    if !(0.81..1.21).contains(&norm2) {
                        self.health.error(10);
                        continue;
                    }
                    self.last_report = now; // gyro/invalid/old-mode traffic is not orientation
                    let s = ImuSample {
                        t: now,
                        qw: w,
                        qx: x,
                        qy: y,
                        qz: z,
                        gx: self.gyro[0],
                        gy: self.gyro[1],
                        gz: self.gyro[2],
                        accuracy: status & 0x03,
                    };
                    self.slot.publish(s, now, &mut self.health);
                }
                Report::Other => {}
            }
        }
    }
}

impl I2cDevice for Bno085 {
    fn address(&self) -> u8 {
        self.config.address as u8
    }

    fn begin(&mut self, now: Instant) {
        self.health.starting(now);
        self.next = now;
        // Already talking to it: just re-send the report settings (a rate change).
        // Otherwise (or if that fails) a full reset.
        self.step = if self.step == Step::Running {
            Step::Configure
        } else {
            Step::Reset
        };
        self.last_report = now;
    }

    /// Console restart: always the full soft reset + configure (`begin` on a
    /// running IMU only re-sends the report settings, which fixes nothing).
    fn restart(&mut self, now: Instant) {
        self.health.starting(now);
        self.next = now;
        self.step = Step::Reset;
        self.last_report = now;
    }
}

impl<B: I2c> I2cDriver<B> for Bno085 {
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
