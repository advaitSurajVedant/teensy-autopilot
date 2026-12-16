//! Every parameter of the flight firmware, in one struct. The console, MAVLink
//! and PARAMS.TXT all read and write this. Tasks keep a copy and refresh it when
//! the change counter moves (`SettingsStore::if_changed`).

use autopilot::app::AutopilotConfig;
use autopilot::core::params::{ParamInfo, Params};
use autopilot::drivers::bno085::Bno085Config;
use autopilot::drivers::gps::GpsConfig;
use autopilot::drivers::ms4525do::Ms4525Config;
use autopilot::drivers::ms5611::Ms5611Config;
use autopilot::drivers::radio::RadioConfig;
use autopilot::drivers::vl53l1x::Vl53l1xConfig;
use autopilot::services::telemetry::TelemetryConfig;

/// Firmware-level settings (buses, servo frame rate, logging).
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
    log_ctrl_hz: Int "log.ctrl_hz" [0, 100] LIVE "est/ctrl/pwm stream rate",
    log_sd: Int "log.sd" [0, 1] LIVE "also log to SD",
});

/// Every parameter (same names as the C++ version).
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
    pub autopilot: AutopilotConfig,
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
    autopilot
});

/// Settings plus a change counter.
pub struct SettingsStore {
    pub values: Settings,
    generation: u32,
}

impl SettingsStore {
    pub fn new(values: Settings) -> Self {
        Self {
            values,
            generation: 1,
        }
    }

    /// A copy of the settings if they changed since `seen` (and updates `seen`).
    /// Start with `seen = 0` to get them the first time.
    pub fn if_changed(&self, seen: &mut u32) -> Option<Settings> {
        if *seen == self.generation {
            return None;
        }
        *seen = self.generation;
        Some(self.values)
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
        self.generation = self.generation.wrapping_add(1).max(1);
    }
}

/// An empty parameter list (to print schema lines without locking the settings).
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
