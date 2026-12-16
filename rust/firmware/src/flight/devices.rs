//! The devices of the flight firmware: names, the health table everyone reads,
//! and restart requests from the console.

use autopilot::core::Health;
use autopilot::drivers::radio::mavlink;

/// Every device, in health-report order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dev {
    Imu,
    Baro,
    Airspeed,
    Range,
    Gps,
    Radio,
}

impl Dev {
    pub const ALL: [Dev; 6] = [
        Dev::Imu,
        Dev::Baro,
        Dev::Airspeed,
        Dev::Range,
        Dev::Gps,
        Dev::Radio,
    ];

    /// The name used in health lines and by `restart <name>`.
    pub fn name(self) -> &'static str {
        match self {
            Dev::Imu => "imu",
            Dev::Baro => "baro",
            Dev::Airspeed => "airspeed",
            Dev::Range => "range",
            Dev::Gps => "gps",
            Dev::Radio => "radio",
        }
    }

    pub fn from_name(name: &str) -> Option<Dev> {
        Dev::ALL.into_iter().find(|d| d.name() == name)
    }

    fn bit(self) -> u8 {
        1 << self as u8
    }
}

/// Latest health of every device (each owner task writes its own).
#[derive(Default)]
pub struct DeviceTable {
    health: [Health; 6],
}

impl DeviceTable {
    pub fn set(&mut self, d: Dev, h: Health) {
        self.health[d as usize] = h;
    }

    pub fn snapshot(&self) -> [(&'static str, Health); 6] {
        core::array::from_fn(|i| (Dev::ALL[i].name(), self.health[i]))
    }

    /// MAVLink SYS_STATUS health bits.
    pub fn sensor_bits(&self, rc_ok: bool) -> u32 {
        let ok = |d: Dev, bit: u32| if self.health[d as usize].ok() { bit } else { 0 };
        ok(Dev::Imu, mavlink::SENSOR_3D_GYRO)
            | ok(Dev::Baro, mavlink::SENSOR_ABSOLUTE_PRESSURE)
            | ok(Dev::Airspeed, mavlink::SENSOR_DIFFERENTIAL_PRESSURE)
            | ok(Dev::Gps, mavlink::SENSOR_GPS)
            | if rc_ok {
                mavlink::SENSOR_RC_RECEIVER
            } else {
                0
            }
    }
}

/// Requests from the console to the task that owns a device.
#[derive(Default)]
pub struct Requests {
    restart: u8,
    pub save_params: bool,
    pub sd_command: Option<u8>, // 1 start, 2 stop, 3 verify, 4 status
    pub i2c_scan: bool,
}

impl Requests {
    /// `restart <name|all>`; false if no device has that name.
    pub fn restart(&mut self, name: &str) -> bool {
        if name == "all" {
            self.restart = 0xFF;
            return true;
        }
        match Dev::from_name(name) {
            Some(d) => {
                self.restart |= d.bit();
                true
            }
            None => false,
        }
    }

    /// True once if a restart of `d` was requested.
    pub fn take_restart(&mut self, d: Dev) -> bool {
        let requested = self.restart & d.bit() != 0;
        self.restart &= !d.bit();
        requested
    }
}
