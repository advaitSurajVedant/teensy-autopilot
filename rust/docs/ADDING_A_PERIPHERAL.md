# Adding a peripheral

Example: a battery monitor (INA219, I2C 0x40) that should be logged, health-checked,
bench-tested on its own, and visible to the autopilot.

## 1. Sample type: `autopilot/src/messages/mod.rs`

```rust
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatterySample {
    pub t: Instant,
    pub volts: f32,
}
impl Sample for BatterySample {
    const STREAM: &'static str = "battery";
    const FIELDS: &'static str = "volts";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t);
        l.f(self.volts, 3);
        l
    }
}
```

## 2. Driver: `autopilot/src/drivers/ina219.rs`

Copy `drivers/ms4525do.rs` (the simplest I2C driver). The shape:

```rust
#[derive(Clone, Copy, Debug)]
pub struct Ina219Config {
    pub address: i32,
    pub period_ms: i32,
}
impl Default for Ina219Config {
    fn default() -> Self {
        Self { address: 0x40, period_ms: 100 }
    }
}
crate::impl_params!(Ina219Config {
    period_ms: Int "batt.period_ms" [10, 5000] LIVE "read interval",
});

#[derive(Default)]
pub struct Ina219 {
    pub health: Health,
    pub slot: Slot<BatterySample>,
    config: Ina219Config,
    timer: Periodic,
}
crate::sensor_device_info!(Ina219, "battery", BatterySample, 500); // stale after 500 ms

impl Ina219 {
    pub fn configure(&mut self, c: &Ina219Config) {
        self.config = *c;
        self.timer.set_period(Duration::from_ms_param(c.period_ms));
    }
}

impl I2cDevice for Ina219 {
    fn address(&self) -> u8 {
        self.config.address as u8
    }
    fn begin(&mut self, now: Instant) {
        self.health.starting(now);
    }
}

impl<B: I2c> I2cDriver<B> for Ina219 {
    fn poll(&mut self, bus: &mut B, now: Instant) -> Instant {
        if self.timer.ready(now) {
            let mut raw = [0u8; 2];
            match bus.write_read(self.config.address as u8, &[0x02], &mut raw) {
                Ok(()) => {
                    let s = BatterySample { t: now, volts: decode_bus_volts(raw) };
                    self.slot.publish(s, now, &mut self.health); // health ok + latest + log line
                }
                Err(_) => {
                    self.health.error(5);
                }
            }
        }
        self.timer.next_due(now) // when the I2C manager should call again
    }
}

/// Free function, so a unit test can check it without a bus.
pub fn decode_bus_volts(raw: [u8; 2]) -> f32 {
    (u16::from_be_bytes(raw) >> 3) as f32 * 0.004
}
```

Add `pub mod ina219;` to `drivers/mod.rs` and a test in `autopilot/tests/drivers.rs`
(`FakeI2c` from `tests/common` plays the chip).

## 3. Bench firmware: one file

`firmware/src/bench/targets/battery.rs` (copy `baro.rs` and change the names):

```rust
impl BenchI2c for Device {
    type Dev = Ina219;
    type Config = Ina219Config;
    const NAME: &'static str = "bench_battery";
    const DEVICE: &'static str = "battery";
    const SCHEMAS: &'static [(&'static str, &'static str)] =
        &[(BatterySample::STREAM, BatterySample::FIELDS), (I2C_STREAM, I2C_FIELDS)];
    fn create(_: &mut Hw) -> Ina219 { Ina219::default() }
    fn configure(dev: &mut Ina219, cfg: &Ina219Config) { dev.configure(cfg); }
}
pub type Target = I2cTarget<Device>;
```

Then register it:

```rust
// firmware/src/bench/mod.rs
#[cfg(feature = "bench-battery")]
#[path = "targets/battery.rs"]
mod target;
```

```toml
# firmware/Cargo.toml [features]
bench-battery = []
```

```ini
; platformio.ini
[env:bench_battery]
custom_cargo = --bin bench --features bench-battery
```

`pio run -e bench_battery -t upload` now gives you logging, `params`, `set`, `restart`,
`i2c scan`, health and per-device bus stats for it. You don't write any of that.

## 4. Bench plan: `tools/bench_plans.py`

```python
def battery_checks(c):
    c.health("default", "battery")
    c.rate("default", "battery", 8, 12)
    c.field("default", "battery", "volts", "median", 11.0, 17.0, note="4S pack connected")

PLANS["battery"] = Plan(
    "bench_battery", "battery", "INA219 battery monitor",
    [("phase", "default", 10, "Pack connected, nothing to do.")],
    battery_checks, "INA219 on the I2C header",
    setup=["INA219 VCC -> 3.3 V", *I2C_WIRING, "Battery through the shunt"],
    plots=[("Battery (V)", "battery", ["volts"])],
)
```

Also add `"battery": "batt."` to `PARAM_PREFIX` in `tools/bench.py`.

## 5. Flight firmware

| where | what |
|---|---|
| `firmware/src/flight/settings.rs` | `pub battery: Ina219Config` in `Settings` + `battery` in its `impl_param_group!` |
| `firmware/src/flight/devices.rs` | `Battery` in `Dev` (+ its name), grow the health table to 7 |
| `firmware/src/flight/tasks/sensors.rs` | a `battery: Ina219` field in `I2cSensors`, add it to `all()`, `DEVS`, `configure()` and `publish()`; `I2cBus` becomes `I2cManager<SensorBus, 5>` |
| `firmware/src/flight/logging.rs` | `(BatterySample::STREAM, BatterySample::FIELDS)` in `SCHEMAS` |

The I2C manager schedules it alongside the others and refuses to start if its address
clashes with another device.

## 6. Use it in the logic (optional)

- New input: a field in `SensorInputs` (`autopilot/src/estimation/mod.rs`), set in
  `I2cSensors::publish()`.
- New condition/event, e.g. failsafe on low battery: add `Event::BatteryLow`, emit it in
  `modes/events.rs`, and add a row in `modes/rules.rs`:
  `row(S::Manual, E::BatteryLow, None, S::Failsafe),`
- A test in `autopilot/tests/logic.rs`.
