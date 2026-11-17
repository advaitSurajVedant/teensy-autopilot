# Adding a peripheral

Example: a battery voltage monitor (INA219, I2C) that should be logged, health-checked,
bench-tested on its own, and visible to the estimator.

## 1. Sample type: `autopilot/src/messages/mod.rs`

```rust
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BatterySample {
    pub t_ms: u32,
    pub volts: f32,
    pub amps: f32,
}
impl Sample for BatterySample {
    const STREAM: &'static str = "battery";
    const FIELDS: &'static str = "volts,amps";
    fn log(&self) -> LogLine {
        let mut l = LogLine::start(Self::STREAM, self.t_ms);
        l.f(self.volts, 3).f(self.amps, 3);
        l
    }
}
```

## 2. Driver: `autopilot/src/drivers/ina219.rs`

Copy `drivers/ms4525do.rs` as a template. A minimal driver:

```rust
#[derive(Clone, Copy, Debug)]
pub struct Ina219Config {
    pub address: i32,
    pub period_ms: i32,
    pub shunt_ohms: f32,
}
impl Default for Ina219Config {
    fn default() -> Self {
        Self { address: 0x40, period_ms: 100, shunt_ohms: 0.1 }
    }
}
crate::impl_params!(Ina219Config {
    period_ms: Int "batt.period_ms" [10, 5000] LIVE "read interval",
    shunt_ohms: Float "batt.shunt" [0.001, 1] LIVE "shunt resistor, ohm",
});

#[derive(Default)]
pub struct Ina219 {
    pub health: Health,
    pub slot: Slot<BatterySample>,
    timer: Periodic,
}
crate::sensor_device_info!(Ina219, "battery", BatterySample, 500); // stale after 500 ms

impl Ina219 {
    pub fn begin(&mut self, config: &Ina219Config, now: u32) {
        self.health.starting(now);
        self.timer = Periodic::new(config.period_ms as u32);
    }
    pub fn poll<B: I2c>(&mut self, bus: &mut B, config: &Ina219Config, now: u32) {
        if !self.timer.ready(now) {
            return;
        }
        let mut raw = [0u8; 2];
        if bus.write_read(config.address as u8, &[0x02], &mut raw).is_err() {
            self.health.error(5); // restart after 5 errors in a row
            return;
        }
        let s = BatterySample { t_ms: now, volts: decode_bus_volts(raw), amps: 0.0 };
        self.slot.publish(s, now, &mut self.health); // health ok + latest value + log line
    }
}

/// Free function, so a unit test can check it without a bus.
pub fn decode_bus_volts(raw: [u8; 2]) -> f32 {
    (u16::from_be_bytes(raw) >> 3) as f32 * 0.004
}
```

Add `pub mod ina219;` to `drivers/mod.rs` and a test in `autopilot/tests/drivers.rs`
(`FakeI2c` from `tests/common` plays the chip).

## 3. Bench firmware: `firmware/src/bench/mod.rs` + `firmware/Cargo.toml` + `platformio.ini`

Copy the `#[cfg(feature = "bench-airspeed")] mod target { ... }` block, rename it to
`bench-battery`, and swap in the new driver. Then:

```toml
# firmware/Cargo.toml [features]
bench-battery = []
```

```ini
; platformio.ini
[env:bench_battery]
custom_cargo = --bin bench --features bench-battery
```

Now `pio run -e bench_battery -t upload` gives you logging, `params`, `set`, `restart`
and health for the new device. You don't write any of that yourself.

## 4. Bench plan: `tools/bench_plans.py`

```python
def battery_checks(c):
    c.health("default", "battery")
    c.rate("default", "battery", 8, 12)
    c.field("default", "battery", "volts", "median", 11.0, 17.0, note="4S pack connected")

BATTERY = Plan("bench_battery", "battery", "INA219 battery monitor", [
    ("phase", "default", 10),
], battery_checks, "INA219 on the I2C header, pack connected")
PLANS["battery"] = BATTERY
```

Also add `"battery": "batt."` to `PARAM_PREFIX` in `tools/bench.py`.
`python tools/bench.py run battery` now produces a report for it.

## 5. Flight firmware: `firmware/src/flight/mod.rs` + `firmware/src/bin/flight.rs`

* Settings: add `pub battery: Ina219Config` to `Settings` and `battery` to its
  `impl_param_group!`. The `batt.*` parameters now exist on the console, MAVLink and PARAMS.TXT.
* Health: add `"battery"` to `DEVICE_NAMES` and grow `Devices` / the `restart` flags by one.
* Schema: add `(BatterySample::STREAM, BatterySample::FIELDS)` to `SCHEMAS`.
* Task: in `sensors`, create it next to the other I2C devices, `begin` / `poll` /
  `update_health` it, and push its log line like the others.
* If the control code needs it: add a field to `SensorInputs`
  (`autopilot/src/algorithms/estimator.rs`) and set it in the `inputs.lock(...)` block.

## 6. Use it in the logic (optional)

* A new condition, e.g. `battery_low`: add it to `Conditions` and set it in `FlightCore::step`.
* A new event/transition, e.g. failsafe on low battery: add `Event::BatteryLow` (emit it in
  `EventDetector::update`) and a row in `autopilot/src/state_machine/flight_rules.rs`:
  `row(S::Manual, E::BatteryLow, None, S::Failsafe),`
* Add a test in `autopilot/tests/logic.rs` for the new transition.
