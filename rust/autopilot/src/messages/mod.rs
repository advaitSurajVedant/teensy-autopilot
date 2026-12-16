//! Plain data passed between drivers, tasks and algorithms. Each sample knows
//! how to log itself; field names match the C++ version exactly.
use crate::core::{Instant, LogLine};

pub mod vehicle;
pub use vehicle::*;

/// A loggable sample.
pub trait Sample: Copy + Default {
    const STREAM: &'static str;
    const FIELDS: &'static str;
    fn log(&self) -> LogLine;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    pub t: Instant,
    pub qw: f32,
    pub qx: f32,
    pub qy: f32,
    pub qz: f32,
    pub gx: f32,
    pub gy: f32,
    pub gz: f32,
    pub accuracy: u8,
}
impl Default for ImuSample {
    fn default() -> Self {
        Self {
            t: Instant::ZERO,
            qw: 1.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            gx: 0.0,
            gy: 0.0,
            gz: 0.0,
            accuracy: 0,
        }
    }
}
impl Sample for ImuSample {
    const STREAM: &'static str = "imu";
    const FIELDS: &'static str = "qw,qx,qy,qz,gx_rps,gy_rps,gz_rps,accuracy";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.f(self.qw, 5).f(self.qx, 5).f(self.qy, 5).f(self.qz, 5);
        l.f(self.gx, 4)
            .f(self.gy, 4)
            .f(self.gz, 4)
            .u(self.accuracy as u32);
        l
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BaroSample {
    pub t: Instant,
    pub pressure_pa: f32,
    pub temp_c: f32,
}
impl Sample for BaroSample {
    const STREAM: &'static str = "baro";
    const FIELDS: &'static str = "pressure_pa,temp_c";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.f(self.pressure_pa, 1).f(self.temp_c, 2);
        l
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirspeedSample {
    pub t: Instant,
    pub diff_pa: f32,
    pub temp_c: f32,
    pub airspeed_mps: f32,
}
impl Sample for AirspeedSample {
    const STREAM: &'static str = "airspeed";
    const FIELDS: &'static str = "diff_pa,temp_c,airspeed_mps";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.f(self.diff_pa, 2)
            .f(self.temp_c, 2)
            .f(self.airspeed_mps, 2);
        l
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RangeSample {
    pub t: Instant,
    pub distance_mm: u16,
    /// 0 = valid; other values are the sensor's range status.
    pub status: u8,
}
impl Sample for RangeSample {
    const STREAM: &'static str = "range";
    const FIELDS: &'static str = "distance_mm,status";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.u(self.distance_mm as u32).u(self.status as u32);
        l
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpsSample {
    pub t: Instant,
    pub fix: u8,
    pub satellites: u8,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_m: f32,
    pub speed_mps: f32,
    pub course_deg: f32,
    pub hdop: f32,
}
impl Default for GpsSample {
    fn default() -> Self {
        Self {
            t: Instant::ZERO,
            fix: 0,
            satellites: 0,
            lat_deg: 0.0,
            lon_deg: 0.0,
            alt_m: 0.0,
            speed_mps: 0.0,
            course_deg: 0.0,
            hdop: 99.0,
        }
    }
}
impl Sample for GpsSample {
    const STREAM: &'static str = "gps";
    const FIELDS: &'static str = "fix,sats,lat_deg,lon_deg,alt_m,speed_mps,course_deg,hdop";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.u(self.fix as u32)
            .u(self.satellites as u32)
            .d(self.lat_deg, 7)
            .d(self.lon_deg, 7);
        l.f(self.alt_m, 1)
            .f(self.speed_mps, 2)
            .f(self.course_deg, 1)
            .f(self.hdop, 2);
        l
    }
}

pub const RC_CHANNELS: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcSample {
    pub t: Instant,
    /// Microseconds, channel 1 first.
    pub ch: [u16; RC_CHANNELS],
}
impl Default for RcSample {
    fn default() -> Self {
        Self {
            t: Instant::ZERO,
            ch: [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000],
        }
    }
}
impl Sample for RcSample {
    const STREAM: &'static str = "rc";
    const FIELDS: &'static str = "ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        for c in self.ch {
            l.u(c as u32);
        }
        l
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RadioStats {
    pub t: Instant,
    pub rx_msgs: u32,
    pub rx_drops: u32,
    pub tx_msgs: u32,
    pub tx_drops: u32,
    pub rssi: u8,
    pub remrssi: u8,
    pub gcs_seen: bool,
}
impl Sample for RadioStats {
    const STREAM: &'static str = "radio";
    const FIELDS: &'static str = "rx_msgs,rx_drops,tx_msgs,tx_drops,rssi,remrssi,gcs_seen";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.u(self.rx_msgs)
            .u(self.rx_drops)
            .u(self.tx_msgs)
            .u(self.tx_drops);
        l.u(self.rssi as u32)
            .u(self.remrssi as u32)
            .b(self.gcs_seen);
        l
    }
}
