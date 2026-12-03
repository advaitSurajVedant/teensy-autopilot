# Adding a peripheral

Example: a battery monitor (INA219, I2C 0x40) that should be logged, health-checked,
tested (on the PC, on the Teensy and with the real chip), and visible to the autopilot.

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

## 2. Driver: `autopilot/src/drivers/ina219/mod.rs`

Copy the `drivers/ms4525do/` folder (the simplest I2C driver) to `drivers/ina219/`. The shape:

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

Add `pub mod ina219;` to `drivers/mod.rs`, and at the end of `ina219/mod.rs`:

```rust
#[cfg(any(test, feature = "testkit"))]
pub mod tests;
```

## 2b. Tests: `autopilot/src/drivers/ina219/tests.rs`

Three kinds, all in this one file ([TESTING.md](TESTING.md)):

```rust
//! Tests for the INA219 battery monitor. PC: `python tools/test.py ina219`.
//! Teensy (logic + real chip): `python tools/test.py ina219 --board`.
use super::*;
use crate::drivers::{I2cDevice, I2cDriver};
use crate::testkit::prelude::*;

crate::cases!("drivers/ina219":
    decodes_bus_volts,
    reads_and_publishes,
    board_test_passes_on_a_fake_chip;
    on_board: reads_a_battery_voltage,
);

/// The chip's side of the bus: answers register 0x02 with 12.0 V. `pub` so other tests can use it.
pub fn fake_ina219(addr: u8, written: &[u8], read: &mut [u8]) -> bool {
    if addr != 0x40 {
        return false; // nobody home: NACK
    }
    if written == [0x02] && read.len() == 2 {
        read.copy_from_slice(&((3000u16 << 3).to_be_bytes())); // 3000 * 4 mV
    }
    true
}

// logic: the maths, no bus
fn decodes_bus_volts() -> TestResult {
    ensure_near!(decode_bus_volts([0x5D, 0xC0]), 12.0, 1e-3);
    Ok(())
}

// logic: the driver against the fake chip, time driven by hand
fn reads_and_publishes() -> TestResult {
    let mut bus = FakeI2c::new(fake_ina219);
    let mut batt = Ina219::default();
    batt.configure(&Ina219Config::default());
    batt.begin(ms(0));
    batt.poll(&mut bus, ms(0));
    ensure_near!(some!(batt.slot.take()).volts, 12.0, 1e-3);
    Ok(())
}

// on_board: the real chip on the real bus
fn reads_a_battery_voltage(board: &mut Board) -> TestResult {
    let mut batt = Ina219::default();
    batt.configure(&Ina219Config::default());
    let mut last = None;
    board.run_i2c(&mut batt, 500, |b| last = b.slot.take().or(last));
    let s = some!(last); // fails with "last is Some" if the chip never answered
    ensure!((6.0..26.0).contains(&s.volts), "{} V: battery connected to VIN+/VIN-?", s.volts);
    Ok(())
}

// the on_board test, tried on the PC against the fake chip
fn board_test_passes_on_a_fake_chip() -> TestResult {
    simulate(fake_ina219).run(reads_a_battery_voltage)
}
```

Then list the part in `ALL_TESTS` (`autopilot/src/lib.rs`): `drivers::ina219::tests::PART,`
(`cargo test` reminds you if you forget), and say what its board test needs in `HARDWARE`
at the top of `tools/test.py`:
`"drivers/ina219": ("INA219 on the I2C bus, battery on VIN+/VIN-", "battery")`.

```sh
python tools/test.py ina219            # PC
python tools/test.py ina219 --board    # Teensy, with the real chip
```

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
- Tests: the new rule in `modes/tests.rs`, the whole chain (battery low -> Failsafe)
  in `app/tests.rs`.
