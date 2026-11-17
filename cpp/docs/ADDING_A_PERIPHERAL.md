# Adding a peripheral

Example: a battery voltage monitor (INA219, I2C) that should be logged, health-checked,
bench-tested on its own, and visible to the estimator.

## 1. Sample type: `src/messages/samples.h`

```cpp
struct BatterySample {
    static constexpr const char* kStream = "battery";
    static constexpr const char* kFields = "volts,amps";
    uint32_t t_ms = 0;
    float volts = 0, amps = 0;
    void log(LogLine& l) const { l.start(kStream, t_ms).f(volts, 3).f(amps, 3); }
};
```

## 2. Driver: `src/drivers/ina219/ina219.h/.cpp`

Copy `drivers/ms4525do/` as a template. A minimal driver:

```cpp
struct Ina219Config {
    int32_t address = 0x40;
    int32_t period_ms = 100;
    float shunt_ohms = 0.1f;
};

class Ina219 : public Sensor<BatterySample> {
public:
    Ina219(I2cBus& bus, Ina219Config& config) : Sensor("battery"), bus_(bus), config_(config) {}

    void register_params(ParamRegistry& p) override {
        p.add_int("batt.period_ms", &config_.period_ms, 10, 5000, "read interval");
        p.add_float("batt.shunt", &config_.shunt_ohms, 0.001f, 1.0f, "shunt resistor, ohm");
    }
    void begin(uint32_t now) override { health_.starting(now); timer_.set_period(config_.period_ms); }
    void poll(uint32_t now) override {
        if (!timer_.ready(now)) return;
        uint8_t reg = 0x02, raw[2];
        if (!bus_.write_read(config_.address, &reg, 1, raw, 2)) { health_.error(now); return; }
        BatterySample s;
        s.t_ms = now;
        s.volts = ((raw[0] << 8 | raw[1]) >> 3) * 0.004f;
        publish(s);  // marks health ok, makes the sample available, queues the log line
    }

private:
    I2cBus& bus_;
    Ina219Config& config_;
    Periodic timer_;
};
```

Keep the decoding in a free function (like `ms4525::decode`) so you can unit-test it.

## 3. Bench firmware: `src/bench/bench_main.cpp` + `platformio.ini`

Add a `BENCH_BATTERY` branch next to the others (include, config object, device object),
then a PlatformIO environment:

```ini
[env:bench_battery]
build_src_filter = ${bench.build_src_filter}
build_flags = ${env.build_flags} -DBENCH_BATTERY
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

`python tools/bench.py run battery` now produces a report for it.

## 5. Flight firmware: `src/app/flight_main.cpp`

* Create the object next to the other I2C devices, add it to `i2c_devices[]` and
  `all_devices[]`. It's now polled by the sensors task, logged, health-reported and its
  parameters exist.
* If the control code needs it: add a `Mailbox<BatterySample>`, publish it in the sensors
  task, and add a field to `SensorInputs` (src/algorithms/estimator.h).

## 6. Use it in the logic (optional)

* A new condition, e.g. `battery_low`: add it to `Conditions` and set it in `FlightCore::step`.
* A new event/transition, e.g. failsafe on low battery: add `Event::BatteryLow` (emit it in
  `EventDetector::update`) and a row in `flight_rules.cpp`:
  `{S::Manual, E::BatteryLow, nullptr, S::Failsafe},`
* Add a unit test in `test/` for the decoding and for the new transition.
