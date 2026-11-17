//! Small NMEA 0183 parser for GGA and RMC. Feed bytes; it reports when a
//! checksum-valid sentence ends.

use core::fmt::Write;

const MPS_PER_KNOT: f32 = 0.514444;
const MAX: usize = 100;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NmeaFix {
    pub gga_time: u32,
    pub quality: u8,
    pub satellites: u8,
    pub hdop: f32,
    pub alt_m: f32,
    pub rmc_time: u32,
    pub rmc_valid: bool,
    pub speed_mps: f32,
    pub course_deg: f32,
    pub lat_deg: f64,
    pub lon_deg: f64,
}
impl Default for NmeaFix {
    fn default() -> Self {
        Self {
            gga_time: 0,
            quality: 0,
            satellites: 0,
            hdop: 99.0,
            alt_m: 0.0,
            rmc_time: 0,
            rmc_valid: false,
            speed_mps: 0.0,
            course_deg: 0.0,
            lat_deg: 0.0,
            lon_deg: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sentence {
    Gga,
    Rmc,
    Other,
}

#[derive(Default)]
pub struct NmeaParser {
    buf: heapless::Vec<u8, MAX>,
    in_sentence: bool,
    fix: NmeaFix,
    checksum_errors: u32,
    sentences: u32,
    bytes: u32,
    recent: Recent,
}

/// Ring of the last received bytes (arrays this long have no `Default`).
struct Recent([u8; RECENT]);
impl Default for Recent {
    fn default() -> Self {
        Recent([0; RECENT])
    }
}

const RECENT: usize = 60;

/// `ddmm.mmmm` + hemisphere -> signed degrees.
pub fn parse_coordinate(value: &str, hemisphere: &str) -> f64 {
    let raw: f64 = value.parse().unwrap_or(0.0);
    let degrees = libm::trunc(raw / 100.0);
    let mut result = degrees + (raw - degrees * 100.0) / 60.0;
    if hemisphere == "S" || hemisphere == "W" {
        result = -result;
    }
    result
}

/// `hhmmss.sss` -> hhmmss * 1000 + ms.
pub fn parse_time(value: &str) -> u32 {
    let t: f64 = value.parse().unwrap_or(0.0);
    (t * 1000.0 + 0.5) as u32
}

fn hex(c: u8) -> Option<u8> {
    (c as char).to_digit(16).map(|d| d as u8)
}

impl NmeaParser {
    pub fn fix(&self) -> &NmeaFix {
        &self.fix
    }
    pub fn checksum_errors(&self) -> u32 {
        self.checksum_errors
    }
    pub fn sentences(&self) -> u32 {
        self.sentences
    }
    /// Everything received, valid or not.
    pub fn bytes(&self) -> u32 {
        self.bytes
    }
    /// The last bytes received (non-printable as '?', ',' as ';'), oldest first.
    /// Shows what the wire carries when nothing parses (wrong baud, bad wiring).
    pub fn recent(&self) -> heapless::String<RECENT> {
        let have = (self.bytes as usize).min(RECENT);
        let mut out = heapless::String::new();
        for i in 0..have {
            let _ = out.push(self.recent.0[(self.bytes as usize - have + i) % RECENT] as char);
        }
        out
    }

    pub fn feed(&mut self, c: u8) -> Option<Sentence> {
        self.recent.0[self.bytes as usize % RECENT] = match c {
            b',' => b';',
            32..=126 => c,
            _ => b'?',
        };
        self.bytes = self.bytes.wrapping_add(1);
        match c {
            b'$' => {
                self.in_sentence = true;
                self.buf.clear();
                None
            }
            b'\r' | b'\n' if self.in_sentence => {
                self.in_sentence = false;
                self.finish()
            }
            _ if self.in_sentence => {
                if self.buf.push(c).is_err() {
                    self.in_sentence = false; // too long: not one of ours
                }
                None
            }
            _ => None,
        }
    }

    fn finish(&mut self) -> Option<Sentence> {
        let buf = core::mem::take(&mut self.buf);
        let Some(star) = buf.iter().position(|&b| b == b'*') else {
            self.checksum_errors += 1;
            return None;
        };
        let (Some(&h), Some(&l)) = (buf.get(star + 1), buf.get(star + 2)) else {
            self.checksum_errors += 1;
            return None;
        };
        let sum = buf[..star].iter().fold(0u8, |a, &b| a ^ b);
        match (hex(h), hex(l)) {
            (Some(h), Some(l)) if sum == (h << 4 | l) => {}
            _ => {
                self.checksum_errors += 1;
                return None;
            }
        }
        self.sentences += 1;
        let Ok(body) = core::str::from_utf8(&buf[..star]) else {
            return Some(Sentence::Other);
        };
        let mut f: heapless::Vec<&str, 24> = heapless::Vec::new();
        for field in body.split(',') {
            if f.push(field).is_err() {
                break;
            }
        }
        let kind = f[0];
        if kind.len() != 5 {
            return Some(Sentence::Other);
        }
        match &kind[2..] {
            "GGA" if f.len() >= 10 => {
                self.fix.gga_time = parse_time(f[1]);
                self.fix.quality = f[6].parse().unwrap_or(0);
                self.fix.satellites = f[7].parse().unwrap_or(0);
                self.fix.hdop = f[8].parse().unwrap_or(99.0);
                if self.fix.quality > 0 {
                    self.fix.lat_deg = parse_coordinate(f[2], f[3]);
                    self.fix.lon_deg = parse_coordinate(f[4], f[5]);
                    self.fix.alt_m = f[9].parse().unwrap_or(0.0);
                }
                Some(Sentence::Gga)
            }
            "RMC" if f.len() >= 10 => {
                self.fix.rmc_time = parse_time(f[1]);
                self.fix.rmc_valid = f[2] == "A";
                if self.fix.rmc_valid {
                    self.fix.lat_deg = parse_coordinate(f[3], f[4]);
                    self.fix.lon_deg = parse_coordinate(f[5], f[6]);
                    self.fix.speed_mps = f[7].parse::<f32>().unwrap_or(0.0) * MPS_PER_KNOT;
                    self.fix.course_deg = f[8].parse().unwrap_or(0.0);
                }
                Some(Sentence::Rmc)
            }
            _ => Some(Sentence::Other),
        }
    }
}

/// `$<body>*hh\r\n` with the checksum filled in.
pub fn make_command(body: &str) -> heapless::String<64> {
    let sum = body.bytes().fold(0u8, |a, b| a ^ b);
    let mut s = heapless::String::new();
    let _ = write!(s, "${}*{:02X}\r\n", body, sum);
    s
}
