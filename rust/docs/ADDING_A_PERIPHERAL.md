# Adding a sensor

This adds a battery monitor (INA219, I2C address 0x40) that is logged, health-checked and tested, first on the PC,
then on the Teensy by itself, then in the flight firmware. Every step here has been compiled; the chip itself is only
an example and hasn't been connected.

For a sensor on a serial port, copy `drivers/gps/` instead. It implements no I2C trait and gets its own task.

## 1. The sample: `autopilot/src/messages/mod.rs`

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

## 2. The driver: `autopilot/src/drivers/ina219/mod.rs`

```rust
//! INA219 battery monitor, I2C.

use embedded_hal::i2c::I2c;

use crate::core::{Duration, Health, Instant, Periodic};
use crate::drivers::{I2cDevice, I2cDriver, Slot};
use crate::messages::BatterySample;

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
                    self.slot.publish(s, now, &mut self.health); // marks it ok and queues the log line
                }
                Err(_) => {
                    self.health.error(5); // fault after 5 in a row
                }
            }
        }
        self.timer.next_due(now) // when to call again
    }
}

/// On its own, so a test can check it without a bus.
pub fn decode_bus_volts(raw: [u8; 2]) -> f32 {
    (u16::from_be_bytes(raw) >> 3) as f32 * 0.004
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
```

Add `pub mod ina219;` to `autopilot/src/drivers/mod.rs`.

## 3. Its tests: `autopilot/src/drivers/ina219/tests.rs`

```rust
//! Tests for the INA219 battery monitor. PC: `python tools/test.py ina219`.
//! Teensy, with the real chip: `python tools/test.py ina219 --board`.

use super::*;
use crate::drivers::{I2cDevice, I2cDriver};
use crate::testkit::prelude::*;

crate::cases!("drivers/ina219":
    decodes_bus_volts,
    reads_and_publishes,
    board_test_passes_on_a_fake_chip;
    on_board: reads_a_battery_voltage,
);

/// The chip's side of the bus: 12.0 V in register 0x02.
pub fn fake_ina219(addr: u8, written: &[u8], read: &mut [u8]) -> bool {
    if addr != 0x40 {
        return false; // nobody answers
    }
    if written == [0x02] && read.len() == 2 {
        read.copy_from_slice(&((3000u16 << 3).to_be_bytes())); // 3000 * 4 mV
    }
    true
}

fn decodes_bus_volts() -> TestResult {
    ensure_near!(decode_bus_volts([0x5D, 0xC0]), 12.0, 1e-3);
    Ok(())
}

fn reads_and_publishes() -> TestResult {
    let mut bus = FakeI2c::new(fake_ina219);
    let mut batt = Ina219::default();
    batt.configure(&Ina219Config::default());
    batt.begin(ms(0));
    batt.poll(&mut bus, ms(0));
    ensure_near!(some!(batt.slot.take()).volts, 12.0, 1e-3);
    Ok(())
}

/// Only on the Teensy, with the real chip.
fn reads_a_battery_voltage(board: &mut Board) -> TestResult {
    let mut batt = Ina219::default();
    batt.configure(&Ina219Config::default());
    let mut last = None;
    board.run_i2c(&mut batt, 500, |b| last = b.slot.take().or(last));
    let s = some!(last); // fails with "last is Some" if the chip never answered
    ensure!((6.0..26.0).contains(&s.volts), "{} V: battery connected to VIN+/VIN-?", s.volts);
    Ok(())
}

/// The test above, tried on the PC against the fake chip.
fn board_test_passes_on_a_fake_chip() -> TestResult {
    simulate(fake_ina219).run(reads_a_battery_voltage)
}
```

Then:

- add `drivers::ina219::tests::PART,` to `ALL_TESTS` in `autopilot/src/lib.rs`
- add a line to `HARDWARE` at the top of `tools/test.py`, so `--board` can say what to connect:
  `"drivers/ina219": ("INA219 on the I2C bus, battery on VIN+/VIN-", "battery"),`

```sh
python tools/test.py ina219            # on the PC
python tools/test.py ina219 --board    # on the Teensy, with the real chip
```

## 4. A bench test for it

`firmware/src/bench/targets/battery.rs`:

```rust
//! bench_battery: the INA219 battery monitor on the sensor I2C bus.

use autopilot::drivers::i2c::{I2C_FIELDS, I2C_STREAM};
use autopilot::drivers::ina219::{Ina219, Ina219Config};
use autopilot::messages::{BatterySample, Sample};

use crate::bench::i2c_target::{BenchI2c, I2cTarget};
use crate::bench::Hw;

pub struct Device;

impl BenchI2c for Device {
    type Dev = Ina219;
    type Config = Ina219Config;
    const NAME: &'static str = "bench_battery";
    const DEVICE: &'static str = "battery";
    const SCHEMAS: &'static [(&'static str, &'static str)] =
        &[(BatterySample::STREAM, BatterySample::FIELDS), (I2C_STREAM, I2C_FIELDS)];
    fn create(_: &mut Hw) -> Ina219 {
        Ina219::default()
    }
    fn configure(dev: &mut Ina219, cfg: &Ina219Config) {
        dev.configure(cfg);
    }
}

pub type Target = I2cTarget<Device>;
```

Register it in four places:

| File | Add |
|---|---|
| `firmware/src/bench/mod.rs` | `#[cfg(feature = "bench-battery")]`, `#[path = "targets/battery.rs"]` and `mod target;`, like the others |
| `firmware/src/bin/bench.rs` | `feature = "bench-battery",` in the list at the top |
| `firmware/Cargo.toml` | `bench-battery = []` under `[features]` |
| `platformio.ini` | `[env:bench_battery]` and `custom_cargo = --bin bench --features bench-battery` |

Then say what a good result looks like, in `tools/bench_plans.py`:

```python
def battery_checks(c):
    c.health("default", "battery")
    c.rate("default", "battery", 8, 12)
    c.field("default", "battery", "volts", "median", 11.0, 17.0, note="4S pack connected")

PLANS["battery"] = Plan(
    "bench_battery", "battery", "INA219 battery monitor",
    [("phase", "default", 10, "Pack connected, nothing to do.")],
    battery_checks, "INA219 on the I2C bus",
    setup=["INA219 VCC -> 3.3 V", *I2C_WIRING, "Battery through the shunt"],
    plots=[("Battery (V)", "battery", ["volts"])],
)
```

and add `"battery": "batt."` to `PARAM_PREFIX` in `tools/bench.py`. Now `python tools/bench.py run battery` uploads it,
records it and writes a report.

## 5. The flight firmware

| File in `firmware/src/flight/` | Change |
|---|---|
| `settings.rs` | `pub battery: Ina219Config` in `Settings`, and `battery` in the `impl_param_group!` below it |
| `devices.rs` | `Battery` in `Dev`, in `Dev::ALL` and in `name()`. The three `6`s become `7`. |
| `tasks/sensors.rs` | a `battery: Ina219` field in `I2cSensors`, in `new()`, `configure()`, `all()` and `DEVS`. The `4`s become `5`. |
| `logging.rs` | `(BatterySample::STREAM, BatterySample::FIELDS)` in `SCHEMAS` |

If the build says the code will not fit, [change one line](ARCHITECTURE.md#if-the-code-doesnt-fit).

## 6. Using it in a decision

- Add a field to `SensorInputs` (`autopilot/src/estimation/mod.rs`), and fill it in `I2cSensors::publish()`.
- For a failsafe on low battery, add `BatteryLow` to `Event` and its name to `as_str()` in `modes/mod.rs`, emit it in
  `modes/events.rs`, and add a row to `modes/rules.rs`: `row(S::Manual, E::BatteryLow, None, S::Failsafe),`
- Test the new rule in `modes/tests.rs` and the whole chain in `app/tests.rs`.
