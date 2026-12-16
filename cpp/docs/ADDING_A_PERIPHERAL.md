# Adding a sensor (C++)

New sensors should go into the [Rust version](../../rust/docs/ADDING_A_PERIPHERAL.md). This is how it works here. The
example is a battery monitor (INA219, I2C address 0x40).

## 1. The sample: `src/messages/samples.h`

```cpp
struct BatterySample {
    static constexpr const char* kStream = "battery";
    static constexpr const char* kFields = "volts";
    uint32_t t_ms = 0;
    float volts = 0;
    void log(LogLine& l) const { l.start(kStream, t_ms).f(volts, 3); }
};
```

## 2. The driver: `src/drivers/ina219/ina219.h`

```cpp
#pragma once

#include "core/time.h"
#include "drivers/device.h"
#include "drivers/i2c_bus.h"
#include "messages/samples.h"

namespace ap {

struct Ina219Config {
    int32_t address = 0x40;
    int32_t period_ms = 100;
};

class Ina219 : public Sensor<BatterySample> {
public:
    Ina219(I2cBus& bus, Ina219Config& config) : Sensor("battery"), bus_(bus), config_(config) {}

    void register_params(ParamRegistry& p) override {
        p.add_int("batt.period_ms", &config_.period_ms, 10, 5000, "read interval", kParamRestartDevice);
    }
    void begin(uint32_t now) override {
        health_.starting(now);
        timer_.set_period(static_cast<uint32_t>(config_.period_ms));
    }
    void poll(uint32_t now) override {
        if (!timer_.ready(now)) return;
        const uint8_t reg = 0x02;
        uint8_t raw[2];
        if (!bus_.write_read(static_cast<uint8_t>(config_.address), &reg, 1, raw, 2)) {
            health_.error(now);
            return;
        }
        BatterySample s;
        s.t_ms = now;
        s.volts = static_cast<float>(((raw[0] << 8) | raw[1]) >> 3) * 0.004f;
        publish(s);  // marks it ok and queues the log line
    }

private:
    I2cBus& bus_;
    Ina219Config& config_;
    Periodic timer_;
};

}  // namespace ap
```

Keep the conversion in a function of its own if it's more than a line, so `test/test_drivers.cpp` can test it. If the
driver has a `.cpp` file, add it to `SOURCES` in `tools/host_tests.py`.

## 3. A bench test for it

- In `src/bench/bench_main.cpp`, add `BENCH_BATTERY` next to every `BENCH_BARO`.
- In `platformio.ini`, copy `[env:bench_baro]` to `[env:bench_battery]` with `-DBENCH_BATTERY`.
- In `tools/bench_plans.py`, add a plan to `PLANS`, like `BARO`. In `tools/bench.py`, add `"battery": "batt."` to
  `PARAM_PREFIX`.

Then `python tools/bench.py run battery` uploads it and writes a report.

## 4. The flight firmware: `src/app/flight_main.cpp`

- Create the config and the device next to the other I2C ones, and add the device to `i2c_devices` and `all_devices`.
  It's then read, logged, health-checked, and its parameters exist.
- If the control code needs it, add a `Mailbox<BatterySample>`, publish to it in the sensors task, and add a field to
  `SensorInputs` in `src/algorithms/estimator.h`.
