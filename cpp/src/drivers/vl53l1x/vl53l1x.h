// VL53L1X time-of-flight rangefinder over I2C (Pololu library) with XSHUT on a GPIO.
//
// begin() holds XSHUT low, then releases it and initializes the sensor a few ms
// later (non-blocking). Ranging runs continuously; each completed measurement
// is published, including invalid ones (status != 0) so the log shows why a
// reading was rejected. Health only counts valid readings as good.
#pragma once

#include <cstdint>

#include "config/board_pins.h"
#include "drivers/device.h"
#include "messages/samples.h"

#ifdef ARDUINO
#include <VL53L1X.h>
#endif

namespace ap {

struct Vl53l1xConfig {
    int32_t address = 0x29;
    int32_t xshut_pin = board::kRangeXshutPin;
    int32_t distance_mode = 2;  // 0 short (1.3 m), 1 medium (3 m), 2 long (4 m)
    int32_t budget_ms = 50;     // timing budget per measurement
    int32_t period_ms = 50;     // >= budget
    int32_t timeout_ms = 1000;  // re-init if no measurement this long
};

class Vl53l1x : public Sensor<RangeSample> {
public:
    explicit Vl53l1x(Vl53l1xConfig& config) : Sensor("range"), config_(config) {}

    void begin(uint32_t now_ms) override;
    void poll(uint32_t now_ms) override;
    void register_params(ParamRegistry& params) override;
    uint32_t stale_after_ms() const override { return 500; }

    uint32_t invalid_readings() const { return invalid_; }

private:
    enum class Step : uint8_t { HoldReset, Boot, Ranging };
    bool configure();

    Vl53l1xConfig& config_;
    Step step_ = Step::HoldReset;
    uint32_t next_ms_ = 0;
    uint32_t last_data_ms_ = 0;
    uint32_t invalid_ = 0;
#ifdef ARDUINO
    VL53L1X sensor_;
#endif
};

}  // namespace ap
