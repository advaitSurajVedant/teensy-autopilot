#include "drivers/vl53l1x/vl53l1x.h"

#ifdef ARDUINO

#include <Arduino.h>
#include <Wire.h>

#include "core/time.h"

namespace ap {

namespace {
constexpr uint32_t kResetHoldMs = 10;
constexpr uint32_t kBootMs = 5;  // datasheet tBOOT is 1.2 ms
constexpr uint32_t kRetryMs = 1000;
}  // namespace

void Vl53l1x::register_params(ParamRegistry& params) {
    params.add_int("range.mode", &config_.distance_mode, 0, 2, "0 short, 1 medium, 2 long", kParamRestartDevice);
    params.add_int("range.budget_ms", &config_.budget_ms, 20, 500, "timing budget", kParamRestartDevice);
    params.add_int("range.period_ms", &config_.period_ms, 20, 1000, "measurement period", kParamRestartDevice);
}

void Vl53l1x::begin(uint32_t now_ms) {
    health_.starting(now_ms);
    pinMode(static_cast<uint8_t>(config_.xshut_pin), OUTPUT);
    digitalWrite(static_cast<uint8_t>(config_.xshut_pin), LOW);  // hold in reset
    step_ = Step::HoldReset;
    next_ms_ = now_ms + kResetHoldMs;
}

bool Vl53l1x::configure() {
    sensor_.setBus(&Wire);
    sensor_.setTimeout(50);
    if (!sensor_.init()) return false;
    if (config_.address != 0x29) sensor_.setAddress(static_cast<uint8_t>(config_.address));
    const auto mode = config_.distance_mode == 0   ? VL53L1X::Short
                      : config_.distance_mode == 1 ? VL53L1X::Medium
                                                   : VL53L1X::Long;
    if (!sensor_.setDistanceMode(mode)) return false;
    if (!sensor_.setMeasurementTimingBudget(static_cast<uint32_t>(config_.budget_ms) * 1000)) return false;
    const int32_t period = config_.period_ms < config_.budget_ms ? config_.budget_ms : config_.period_ms;
    sensor_.startContinuous(static_cast<uint32_t>(period));
    return sensor_.last_status == 0;
}

void Vl53l1x::poll(uint32_t now_ms) {
    if (!time_reached(now_ms, next_ms_)) return;

    switch (step_) {
        case Step::HoldReset:
            digitalWrite(static_cast<uint8_t>(config_.xshut_pin), HIGH);  // release reset
            step_ = Step::Boot;
            next_ms_ = now_ms + kBootMs;
            return;

        case Step::Boot:
            if (!configure()) {
                health_.fault(now_ms);
                begin(now_ms);
                next_ms_ = now_ms + kRetryMs;
                return;
            }
            step_ = Step::Ranging;
            last_data_ms_ = now_ms;
            return;

        case Step::Ranging:
            if (sensor_.dataReady()) {
                const uint16_t mm = sensor_.read(false);
                if (sensor_.timeoutOccurred() || sensor_.last_status != 0) {
                    health_.error(now_ms);
                } else {
                    last_data_ms_ = now_ms;
                    RangeSample s;
                    s.t_ms = now_ms;
                    s.distance_mm = mm;
                    s.status = static_cast<uint8_t>(sensor_.ranging_data.range_status);
                    if (s.status == 0) {
                        publish(s);
                    } else {
                        ++invalid_;  // e.g. nothing in range: log it, but it's not a good sample
                        publish_invalid(s);
                    }
                }
            }
            if (elapsed(now_ms, last_data_ms_) > static_cast<uint32_t>(config_.timeout_ms)) {
                health_.fault(now_ms);
                begin(now_ms);
            }
            return;
    }
}

}  // namespace ap

#endif  // ARDUINO
