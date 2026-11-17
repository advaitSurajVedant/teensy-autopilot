//! Pieces of the flight firmware that aren't tasks: the settings (every
//! parameter), the device health table, the log router and console actions.

use autopilot::core::params::{ParamInfo, Params};
use autopilot::core::{Health, LogLine, LogOutput};
use autopilot::drivers::bno085::Bno085Config;
use autopilot::drivers::gps::GpsConfig;
use autopilot::drivers::ms4525do::Ms4525Config;
use autopilot::drivers::ms5611::Ms5611Config;
use autopilot::drivers::radio::mavlink;
use autopilot::drivers::radio::RadioConfig;
use autopilot::drivers::vl53l1x::Vl53l1xConfig;
use autopilot::flight_core::{FlightConfig, StateEvent};
use autopilot::messages::*;
use autopilot::services::console;
use autopilot::services::telemetry::TelemetryConfig;
use autopilot::state_machine::{Event, FlightState};
use firmware::platform::sd::SdStats;
use heapless::{Deque, String, Vec};
use rtic::Mutex;

// ---------------------------------------------------------------- settings

#[derive(Clone, Copy, Debug)]
pub struct SystemSettings {
    pub i2c_hz: i32,
    pub pwm_rate_hz: i32,
    pub log_rc_hz: i32,
    pub log_ctrl_hz: i32,
    pub log_sd: i32,
}
impl Default for SystemSettings {
    fn default() -> Self {
        Self {
            i2c_hz: 400_000,
            pwm_rate_hz: 50,
            log_rc_hz: 10,
            log_ctrl_hz: 20,
            log_sd: 1,
        }
    }
}
autopilot::impl_params!(SystemSettings {
    i2c_hz: Int "i2c.hz" [100000, 1000000] REBOOT "I2C clock",
    pwm_rate_hz: Int "pwm.rate_hz" [40, 400] REBOOT "servo frame rate",
    log_rc_hz: Int "log.rc_hz" [0, 100] LIVE "rc stream rate",
    log_ctrl_hz: Int "log.ctrl_hz" [0, 100] REBOOT "est/ctrl/pwm stream rate",
    log_sd: Int "log.sd" [0, 1] LIVE "also log to SD",
});

/// Every parameter of the flight firmware (same names as the C++ branch).
#[derive(Clone, Copy, Debug, Default)]
pub struct Settings {
    pub system: SystemSettings,
    pub imu: Bno085Config,
    pub baro: Ms5611Config,
    pub air: Ms4525Config,
    pub range: Vl53l1xConfig,
    pub gps: GpsConfig,
    pub radio: RadioConfig,
    pub telemetry: TelemetryConfig,
    pub flight: FlightConfig,
}
autopilot::impl_param_group!(Settings {
    system,
    imu,
    baro,
    air,
    range,
    gps,
    radio,
    telemetry,
    flight
});

/// Settings plus a change counter; tasks copy the values when it changes.
pub struct SettingsStore {
    pub values: Settings,
    pub generation: u32,
}
impl SettingsStore {
    pub fn new(values: Settings) -> Self {
        Self {
            values,
            generation: 1,
        }
    }
}
impl Params for SettingsStore {
    fn count(&self) -> usize {
        self.values.count()
    }
    fn info(&self, i: usize) -> &'static ParamInfo {
        self.values.info(i)
    }
    fn get(&self, i: usize) -> f32 {
        self.values.get(i)
    }
    fn store(&mut self, i: usize, v: f32) {
        self.values.store(i, v);
        self.generation = self.generation.wrapping_add(1);
    }
}

/// An empty parameter list (for printing schema lines at startup).
pub struct NoParams;
impl Params for NoParams {
    fn count(&self) -> usize {
        0
    }
    fn info(&self, _: usize) -> &'static ParamInfo {
        unreachable!()
    }
    fn get(&self, _: usize) -> f32 {
        0.0
    }
    fn store(&mut self, _: usize, _: f32) {}
}

// ---------------------------------------------------------------- devices

/// Index = position in the restart flags and the health table.
pub const DEVICE_NAMES: &[&str] = &["imu", "baro", "airspeed", "range", "gps", "radio"];

#[derive(Default)]
pub struct Devices {
    health: [Health; 6],
}
impl Devices {
    pub fn set(&mut self, i: usize, h: Health) {
        self.health[i] = h;
    }
    pub fn snapshot(&self) -> [(&'static str, Health); 6] {
        core::array::from_fn(|i| (DEVICE_NAMES[i], self.health[i]))
    }
    /// MAVLink SYS_STATUS health bits.
    pub fn sensor_bits(&self, rc_ok: bool) -> u32 {
        let h = &self.health;
        let bit = |ok: bool, b: u32| if ok { b } else { 0 };
        bit(h[0].ok(), mavlink::SENSOR_3D_GYRO)
            | bit(h[1].ok(), mavlink::SENSOR_ABSOLUTE_PRESSURE)
            | bit(h[2].ok(), mavlink::SENSOR_DIFFERENTIAL_PRESSURE)
            | bit(h[4].ok(), mavlink::SENSOR_GPS)
            | bit(rc_ok, mavlink::SENSOR_RC_RECEIVER)
    }
}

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
    (SdStats::STREAM, SdStats::FIELDS),
];

pub const HELP: &[&str] = &[
    "save  (write PARAMS.TXT)",
    "arm | disarm  (needs sys.console_arm 1)",
    "state  (current flight state)",
];

// ---------------------------------------------------------------- logging

/// Byte queues of log lines for the USB and SD consumers. Data lines respect
/// "log off" on USB; '#' meta lines (commands, changes, state) always go out.
pub struct LogRouter {
    usb: Deque<u8, 16384>,
    sd: Deque<u8, 32768>,
    pub usb_data: bool,
    pub sd_enabled: bool,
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
        if self.sd_enabled && !push(&mut self.sd, line.as_bytes()) {
            self.sd_dropped += 1;
        }
    }
    pub fn push_meta<T: AsRef<[u8]> + ?Sized>(&mut self, line: &T) {
        let bytes = line.as_ref();
        if !push(&mut self.usb, bytes) {
            self.usb_dropped += 1;
        }
        if self.sd_enabled && !push(&mut self.sd, bytes) {
            self.sd_dropped += 1;
        }
    }
    pub fn pop_usb(&mut self, out: &mut [u8]) -> usize {
        pop(&mut self.usb, out)
    }
    pub fn pop_sd(&mut self, out: &mut [u8]) -> usize {
        pop(&mut self.sd, out)
    }
    pub fn report_drops(&mut self, now: u32) {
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

// ---------------------------------------------------------------- console actions

/// A console command the flight firmware handles itself (copied out of the
/// console's line buffer so the settings lock can be released first).
pub enum ConsoleAction {
    Restart(String<16>),
    Command(Vec<String<24>, 4>),
}

impl ConsoleAction {
    pub fn restart(name: &str) -> Self {
        ConsoleAction::Restart(String::try_from(name).unwrap_or_default())
    }
    pub fn command(args: &[&str]) -> Self {
        ConsoleAction::Command(
            args.iter()
                .map(|a| String::try_from(*a).unwrap_or_default())
                .take(4)
                .collect(),
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn run(
        &self,
        now: u32,
        state: FlightState,
        console_arm: bool,
        out: &mut LogRouter,
        requests: &mut impl Mutex<T = Deque<Event, 8>>,
        save: &mut impl Mutex<T = bool>,
        restart: &mut impl Mutex<T = [bool; 6]>,
    ) {
        match self {
            ConsoleAction::Restart(name) => {
                let mut found = false;
                restart.lock(|r| {
                    for (i, d) in DEVICE_NAMES.iter().enumerate() {
                        if name.as_str() == "all" || name.as_str() == *d {
                            r[i] = true;
                            found = true;
                        }
                    }
                });
                if found {
                    console::ok(out, "restart requested");
                } else {
                    console::error(out, "no such device");
                }
            }
            ConsoleAction::Command(args) => match args.first().map(|a| a.as_str()) {
                Some("save") => {
                    save.lock(|s| *s = true);
                    console::ok(out, "saving PARAMS.TXT");
                }
                Some(cmd @ ("arm" | "disarm")) => {
                    if !console_arm {
                        console::error(out, "console arming is off (set sys.console_arm 1, bench use only, props off)");
                    } else {
                        let e = if cmd == "arm" {
                            Event::ArmRequest
                        } else {
                            Event::DisarmRequest
                        };
                        requests.lock(|q| q.push_back(e).ok());
                        console::ok(out, "request sent to state machine");
                    }
                }
                Some("state") => {
                    let mut l = LogLine::start("#state", now);
                    l.s(state.as_str());
                    out.line(&mut l);
                }
                _ => console::error(out, "unknown command (try help)"),
            },
        }
    }
}
