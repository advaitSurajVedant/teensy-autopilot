//! The I2C bus task: the I2C manager runs the IMU, baro, airspeed sensor and
//! rangefinder, each when it is due, and this task shares their samples.

use autopilot::core::{Duration, Periodic};
use autopilot::drivers::bno085::Bno085;
use autopilot::drivers::i2c::{log_scan, Device, I2cManager};
use autopilot::drivers::ms4525do::Ms4525do;
use autopilot::drivers::ms5611::Ms5611;
use autopilot::drivers::vl53l1x::Vl53l1x;
use autopilot::drivers::DeviceInfo;
use autopilot::estimation::SensorInputs;
use autopilot::services::console;
use firmware::platform::{clock, i2c::SensorBus};
use rtic::Mutex;
use teensy4_bsp::hal::gpio::Output;

use crate::app::sensors::Context;
use crate::flight::devices::{Dev, DeviceTable};
use crate::flight::logging::{self, LogRouter};
use crate::flight::settings::Settings;
use crate::flight::sleep_until;

pub type I2cBus = I2cManager<SensorBus, 4>;

/// The devices on the sensor I2C bus.
pub struct I2cSensors {
    pub imu: Bno085,
    pub baro: Ms5611,
    pub air: Ms4525do,
    pub range: Vl53l1x<Output>,
}

impl I2cSensors {
    pub fn new(xshut: Output) -> Self {
        Self {
            imu: Bno085::new(),
            baro: Ms5611::new(),
            air: Ms4525do::new(),
            range: Vl53l1x::new(xshut),
        }
    }

    pub fn configure(&mut self, s: &Settings) {
        self.imu.configure(&s.imu);
        self.baro.configure(&s.baro);
        self.air.configure(&s.air);
        self.range.configure(&s.range);
    }

    /// The list the I2C manager runs (same order as `DEVS`).
    pub fn all(&mut self) -> [Device<'_, SensorBus>; 4] {
        [
            &mut self.imu,
            &mut self.baro,
            &mut self.air,
            &mut self.range,
        ]
    }

    const DEVS: [Dev; 4] = [Dev::Imu, Dev::Baro, Dev::Airspeed, Dev::Range];

    /// Latest samples -> shared inputs, health table and log.
    fn publish(
        &mut self,
        inputs: &mut impl Mutex<T = SensorInputs>,
        health: &mut impl Mutex<T = DeviceTable>,
        logs: &mut impl Mutex<T = LogRouter>,
    ) {
        let baro_fresh = self.baro.slot.take().is_some();
        inputs.lock(|i| {
            i.imu = *self.imu.slot.latest();
            i.imu_ok = self.imu.health().ok();
            i.baro = *self.baro.slot.latest();
            i.baro_ok = self.baro.health().ok();
            i.baro_fresh |= baro_fresh; // the control task clears it
            i.air = *self.air.slot.latest();
            i.air_ok = self.air.health().ok();
            i.range = *self.range.slot.latest();
            i.range_ok = self.range.health().ok();
        });
        let all = self.all();
        health.lock(|h| {
            for (d, dev) in Self::DEVS.iter().zip(all.iter()) {
                h.set(*d, *dev.health());
            }
        });
        let lines = self.all().map(|d| d.take_log_line());
        logs.lock(|logs| {
            for l in lines.into_iter().flatten() {
                logging::data(logs, l);
            }
        });
    }
}

pub async fn sensors(mut cx: Context<'_>) {
    let i2c = cx.local.i2c;
    let devices = cx.local.i2c_sensors;
    let mut seen = 0;
    if let Some(s) = cx.shared.settings.lock(|s| s.if_changed(&mut seen)) {
        devices.configure(&s);
    }
    if let Err(clash) = I2cBus::check(&devices.all()) {
        cx.shared
            .logs
            .lock(|logs| console::error(logs, clash.second)); // two devices at one address
    }
    i2c.begin(&mut devices.all());
    let mut report = Periodic::new(Duration::from_secs(1));

    loop {
        if let Some(s) = cx.shared.settings.lock(|s| s.if_changed(&mut seen)) {
            devices.configure(&s);
        }
        let (restart, scan) = cx.shared.requests.lock(|r| {
            let restart = I2cSensors::DEVS.map(|d| r.take_restart(d));
            (restart, core::mem::take(&mut r.i2c_scan))
        });
        for (d, wanted) in I2cSensors::DEVS.iter().zip(restart) {
            if wanted {
                i2c.restart(&mut devices.all(), d.name());
            }
        }
        if scan {
            let found = i2c.scan();
            cx.shared
                .logs
                .lock(|logs| log_scan(&found, clock::now(), logs));
        }

        let next = i2c.run(&mut devices.all());
        devices.publish(
            &mut cx.shared.sensors,
            &mut cx.shared.health,
            &mut cx.shared.logs,
        );
        if report.ready(clock::now()) {
            cx.shared.logs.lock(|logs| i2c.report(&devices.all(), logs));
        }
        sleep_until(next).await;
    }
}
