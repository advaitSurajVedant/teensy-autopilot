// Health of one device, the same for every driver.
//
//   Off ──begin()──> Starting ──first good sample──> Ok
//                        │                            │ no sample for stale_after_ms
//                        └──errors──> Fault <──errors─┴──> Stale
//
// The driver calls starting()/sample_ok()/error(). Everyone else only reads.
#pragma once

#include <cstdint>

#include "core/time.h"

namespace ap {

enum class HealthState : uint8_t { Off, Starting, Ok, Stale, Fault };

inline const char* to_string(HealthState s) {
    switch (s) {
        case HealthState::Off: return "off";
        case HealthState::Starting: return "starting";
        case HealthState::Ok: return "ok";
        case HealthState::Stale: return "stale";
        case HealthState::Fault: return "fault";
    }
    return "?";
}

class Health {
public:
    void starting(uint32_t now) {
        state_ = HealthState::Starting;
        started_ms_ = now;
    }

    void sample_ok(uint32_t now) {
        state_ = HealthState::Ok;
        last_ok_ms_ = now;
        ++ok_count_;
        consecutive_errors_ = 0;
    }

    // Returns true when the driver should give up and restart the device.
    bool error(uint32_t now, uint32_t max_consecutive = 5) {
        ++error_count_;
        ++consecutive_errors_;
        if (consecutive_errors_ >= max_consecutive) {
            state_ = HealthState::Fault;
            fault_ms_ = now;
            return true;
        }
        return false;
    }

    void fault(uint32_t now) {
        state_ = HealthState::Fault;
        fault_ms_ = now;
        ++error_count_;
    }

    // Called once per cycle by the owner of the device.
    void update(uint32_t now, uint32_t stale_after_ms) {
        if (state_ == HealthState::Ok && elapsed(now, last_ok_ms_) > stale_after_ms) {
            state_ = HealthState::Stale;
        }
    }

    bool ok() const { return state_ == HealthState::Ok; }
    HealthState state() const { return state_; }
    uint32_t ok_count() const { return ok_count_; }
    uint32_t error_count() const { return error_count_; }
    uint32_t last_ok_ms() const { return last_ok_ms_; }
    uint32_t started_ms() const { return started_ms_; }
    uint32_t fault_ms() const { return fault_ms_; }

private:
    HealthState state_ = HealthState::Off;
    uint32_t ok_count_ = 0;
    uint32_t error_count_ = 0;
    uint32_t consecutive_errors_ = 0;
    uint32_t last_ok_ms_ = 0;
    uint32_t started_ms_ = 0;
    uint32_t fault_ms_ = 0;
};

}  // namespace ap
