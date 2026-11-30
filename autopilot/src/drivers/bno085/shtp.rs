//! SHTP framing and SH-2 report decoding for the BNO085 (pure functions, unit tested).
//! Reference: CEVA "SH-2 Reference Manual" and "Sensor Hub Transport Protocol".

pub const CHANNEL_EXECUTABLE: u8 = 1;
pub const CHANNEL_CONTROL: u8 = 2;
pub const CHANNEL_REPORTS: u8 = 3;

/// Largest single I2C read (the i.MX RT LPI2C receives at most 255 bytes per command).
pub const MAX_READ: usize = 252;

pub const EXEC_RESET: u8 = 1;
pub const EXEC_RESET_COMPLETE: u8 = 1;

pub const SET_FEATURE: u8 = 0xFD;
pub const GYROSCOPE_CALIBRATED: u8 = 0x02;
pub const ROTATION_VECTOR: u8 = 0x05;
pub const GAME_ROTATION_VECTOR: u8 = 0x08;
const BASE_TIMESTAMP: u8 = 0xFB;
const TIMESTAMP_REBASE: u8 = 0xFA;

pub fn header(len: u16, channel: u8, seq: u8) -> [u8; 4] {
    [len as u8, (len >> 8) as u8, channel, seq]
}

/// (length, continuation flag, channel)
pub fn parse_header(h: &[u8; 4]) -> (usize, bool, u8) {
    let raw = u16::from_le_bytes([h[0], h[1]]);
    ((raw & 0x7FFF) as usize, raw & 0x8000 != 0, h[2])
}

/// "Set Feature" command enabling a report at an interval (17 bytes).
pub fn set_feature(report_id: u8, interval_us: u32) -> [u8; 17] {
    let mut p = [0u8; 17];
    p[0] = SET_FEATURE;
    p[1] = report_id;
    p[5..9].copy_from_slice(&interval_us.to_le_bytes());
    p
}

/// Length of an input report by id, including the 4-byte common header.
fn report_len(id: u8) -> Option<usize> {
    Some(match id {
        0x01 | 0x02 | 0x03 | 0x04 | 0x06 => 10, // accel, gyro, mag, linear accel, gravity
        0x05 | 0x09 => 14,                      // rotation vector, geomagnetic RV
        0x07 | 0x0F | 0x15 | 0x16 | 0x17 => 16, // uncalibrated / raw
        0x08 => 12,                             // game rotation vector
        BASE_TIMESTAMP | TIMESTAMP_REBASE => 5,
        _ => return None,
    })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Report {
    Rotation {
        game: bool,
        w: f32,
        x: f32,
        y: f32,
        z: f32,
        status: u8,
    },
    Gyro {
        x: f32,
        y: f32,
        z: f32,
    },
    Other,
}

fn q(b: &[u8], i: usize, q_point: i32) -> f32 {
    i16::from_le_bytes([b[i], b[i + 1]]) as f32 / (1i32 << q_point) as f32
}

/// Iterates over the reports in one channel-3 payload.
pub struct Reports<'a> {
    data: &'a [u8],
}

impl<'a> Reports<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data }
    }
}

impl Iterator for Reports<'_> {
    type Item = Report;
    fn next(&mut self) -> Option<Report> {
        loop {
            let id = *self.data.first()?;
            let len = report_len(id)?; // unknown id: stop (can't know its length)
            if self.data.len() < len {
                return None;
            }
            let r = &self.data[..len];
            self.data = &self.data[len..];
            return Some(match id {
                BASE_TIMESTAMP | TIMESTAMP_REBASE => continue,
                ROTATION_VECTOR | GAME_ROTATION_VECTOR => Report::Rotation {
                    game: id == GAME_ROTATION_VECTOR,
                    x: q(r, 4, 14),
                    y: q(r, 6, 14),
                    z: q(r, 8, 14),
                    w: q(r, 10, 14),
                    status: r[2],
                },
                GYROSCOPE_CALIBRATED => Report::Gyro {
                    x: q(r, 4, 9),
                    y: q(r, 6, 9),
                    z: q(r, 8, 9),
                },
                _ => Report::Other,
            });
        }
    }
}
