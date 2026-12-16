//! Where log lines go: two byte queues, one drained to USB by the console task,
//! one to the SD card by the SD task. Data lines respect `log off` (USB) and
//! `log.sd 0` (SD); '#' lines (commands, changes, state) always go to both.

use autopilot::core::{Instant, LogLine, LogOutput};
use autopilot::drivers::i2c::{I2C_FIELDS, I2C_STREAM};
use autopilot::drivers::PortStats;
use autopilot::messages::*;
use autopilot::modes::StateEvent;
use firmware::platform::sd::SdStats;
use heapless::{Deque, String};

/// (stream, fields) of everything the flight firmware logs (`schema` command).
pub const SCHEMAS: &[(&str, &str)] = &[
    (ImuSample::STREAM, ImuSample::FIELDS),
    (BaroSample::STREAM, BaroSample::FIELDS),
    (AirspeedSample::STREAM, AirspeedSample::FIELDS),
    (RangeSample::STREAM, RangeSample::FIELDS),
    (GpsSample::STREAM, GpsSample::FIELDS),
    (RcSample::STREAM, RcSample::FIELDS),
    (RadioStats::STREAM, RadioStats::FIELDS),
    (VehicleState::STREAM, VehicleState::FIELDS),
    (ControlStatus::STREAM, ControlStatus::FIELDS),
    (StateEvent::STREAM, StateEvent::FIELDS),
    ("pwm", "ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8,ch9,ch10,ch11,ch12"),
    (I2C_STREAM, I2C_FIELDS),
    (PortStats::STREAM, PortStats::FIELDS),
    (SdStats::STREAM, SdStats::FIELDS),
];

/// Byte queues of log lines for the USB and SD consumers. Data lines respect
/// "log off" on USB; '#' meta lines (commands, changes, state) always go out.
pub struct LogRouter {
    usb: Deque<u8, 16384>,
    sd: Deque<u8, 32768>,
    pub usb_data: bool,
    pub sd_enabled: bool,
    pub sd_paused: bool,
    pub usb_dropped: u32,
    pub sd_dropped: u32,
    reported: (u32, u32),
}
impl Default for LogRouter {
    fn default() -> Self {
        Self {
            usb: Deque::new(),
            sd: Deque::new(),
            usb_data: true,
            sd_enabled: true,
            sd_paused: false,
            usb_dropped: 0,
            sd_dropped: 0,
            reported: (0, 0),
        }
    }
}

fn push<const N: usize>(q: &mut Deque<u8, N>, bytes: &[u8]) -> bool {
    if N - q.len() < bytes.len() {
        return false; // whole line or nothing
    }
    for &b in bytes {
        let _ = q.push_back(b);
    }
    true
}

fn pop<const N: usize>(q: &mut Deque<u8, N>, out: &mut [u8]) -> usize {
    let mut n = 0;
    while n < out.len() {
        match q.pop_front() {
            Some(b) => {
                out[n] = b;
                n += 1;
            }
            None => break,
        }
    }
    n
}

impl LogRouter {
    pub fn push_data(&mut self, line: &str) {
        if self.usb_data && !push(&mut self.usb, line.as_bytes()) {
            self.usb_dropped += 1;
        }
        if self.sd_enabled && !self.sd_paused && !push(&mut self.sd, line.as_bytes()) {
            self.sd_dropped += 1;
        }
    }
    pub fn push_meta<T: AsRef<[u8]> + ?Sized>(&mut self, line: &T) {
        let bytes = line.as_ref();
        if !push(&mut self.usb, bytes) {
            self.usb_dropped += 1;
        }
        if self.sd_enabled && !self.sd_paused && !push(&mut self.sd, bytes) {
            self.sd_dropped += 1;
        }
    }
    pub fn pop_usb(&mut self, out: &mut [u8]) -> usize {
        pop(&mut self.usb, out)
    }
    pub fn pop_sd(&mut self, out: &mut [u8]) -> usize {
        pop(&mut self.sd, out)
    }
    pub fn report_drops(&mut self, now: Instant) {
        if (self.usb_dropped, self.sd_dropped) != self.reported {
            self.reported = (self.usb_dropped, self.sd_dropped);
            let mut l = LogLine::start("#dropped", now);
            l.u(self.usb_dropped).u(self.sd_dropped);
            self.push_meta(l.finish());
        }
    }
}

/// Console replies and other '#' lines written through the router.
impl LogOutput for LogRouter {
    fn write_str(&mut self, text: &str) {
        self.push_meta(text);
    }
}

/// Collects text (e.g. PARAMS.TXT warnings) to log later.
#[derive(Default)]
pub struct Collect {
    pub text: String<1024>,
}
impl LogOutput for Collect {
    fn write_str(&mut self, text: &str) {
        let _ = self.text.push_str(text);
    }
}

/// Logs a line through the router (data line).
pub fn data(logs: &mut LogRouter, mut line: LogLine) {
    logs.push_data(line.finish());
}
