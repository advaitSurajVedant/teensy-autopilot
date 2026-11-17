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
//! learn the length, then read the whole packet.

pub mod shtp;

use embedded_hal::i2c::I2c;

use crate::core::{elapsed, time_reached, Health};
use crate::drivers::Slot;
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

const BOOT_WAIT_MS: u32 = 300;
const RETRY_MS: u32 = 1000;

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
    step: Step,
    next_ms: u32,
    last_report_ms: u32,
    seq: [u8; 6],
    gyro: [f32; 3],
    resets: u32,
    address: u8,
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
            step: Step::Reset,
            next_ms: 0,
            last_report_ms: 0,
            seq: [0; 6],
            gyro: [0.0; 3],
            resets: 0,
            address: 0x4A,
        }
    }

    pub fn resets_seen(&self) -> u32 {
        self.resets
    }

    pub fn begin(&mut self, config: &Bno085Config, now: u32) {
        self.address = config.address as u8;
        self.health.starting(now);
        self.step = Step::Reset;
        self.next_ms = now;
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
        bus.write(self.address, &packet[..len]).is_ok()
    }

    fn enable_reports<B: I2c>(&mut self, bus: &mut B, config: &Bno085Config) -> bool {
        let interval_us = 1_000_000 / config.rate_hz.max(1) as u32;
        let rotation = if config.game_rotation != 0 {
            shtp::GAME_ROTATION_VECTOR
        } else {
            shtp::ROTATION_VECTOR
        };
        self.send(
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
        bus.read(self.address, &mut header).map_err(|_| ())?;
        let (len, continuation, channel) = shtp::parse_header(&header);
        if len <= 4 {
            return Ok(None);
        }
        let n = len.min(MAX_READ);
        bus.read(self.address, &mut buf[..n]).map_err(|_| ())?;
        if continuation || len > MAX_READ {
            return Ok(Some((0xFF, 0))); // part of a big packet we don't need (e.g. advertisement)
        }
        Ok(Some((channel, n - 4)))
    }

    pub fn poll<B: I2c>(&mut self, bus: &mut B, config: &Bno085Config, now: u32) {
        if !time_reached(now, self.next_ms) {
            return;
        }
        match self.step {
            Step::Reset => {
                if self.send(bus, CHANNEL_EXECUTABLE, &[shtp::EXEC_RESET]) {
                    self.step = Step::Boot;
                    self.next_ms = now.wrapping_add(BOOT_WAIT_MS);
                } else {
                    self.health.fault();
                    self.next_ms = now.wrapping_add(RETRY_MS);
                }
            }
            Step::Boot => {
                // Drain the boot messages (advertisement, reset complete...).
                let mut buf = [0u8; MAX_READ];
                for _ in 0..8 {
                    match self.read_packet(bus, &mut buf) {
                        Ok(Some(_)) => continue,
                        Ok(None) => break,
                        Err(()) => {
                            self.health.fault();
                            self.step = Step::Reset;
                            self.next_ms = now.wrapping_add(RETRY_MS);
                            return;
                        }
                    }
                }
                self.step = Step::Configure;
            }
            Step::Configure => {
                if self.enable_reports(bus, config) {
                    self.step = Step::Running;
                    self.last_report_ms = now;
                } else {
                    self.health.fault();
                    self.step = Step::Reset;
                    self.next_ms = now.wrapping_add(RETRY_MS);
                }
            }
            Step::Running => self.run(bus, config, now),
        }
    }

    fn run<B: I2c>(&mut self, bus: &mut B, config: &Bno085Config, now: u32) {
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
        if elapsed(now, self.last_report_ms) > config.timeout_ms as u32 {
            self.health.fault();
            self.step = Step::Reset;
        }
    }

    fn handle_reports(&mut self, payload: &[u8], now: u32) {
        for report in shtp::Reports::new(payload) {
            self.last_report_ms = now;
            match report {
                Report::Gyro { x, y, z } => self.gyro = [x, y, z],
                Report::Rotation { w, x, y, z, status } => {
                    let norm2 = w * w + x * x + y * y + z * z;
                    if !(0.81..1.21).contains(&norm2) {
                        self.health.error(10);
                        continue;
                    }
                    let s = ImuSample {
                        t_ms: now,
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
