// Time helpers that are safe across the 49-day millis() rollover.
//
// Everything in the autopilot takes `now_ms` as an argument instead of calling
// millis() itself. That keeps drivers and algorithms testable on a PC.
#pragma once

#include <cstdint>

namespace ap {

// True once `now` has reached or passed `deadline` (wrap-safe).
inline bool time_reached(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

// Milliseconds elapsed since `since` (wrap-safe).
inline uint32_t elapsed(uint32_t now, uint32_t since) { return now - since; }

// Fires once per period. If calls are late it skips missed periods instead of
// firing several times in a burst, and counts how many were skipped.
class Periodic {
public:
    explicit Periodic(uint32_t period_ms = 0) : period_ms_(period_ms) {}

    void set_period(uint32_t period_ms) { period_ms_ = period_ms; }
    uint32_t period() const { return period_ms_; }
    uint32_t missed() const { return missed_; }

    bool ready(uint32_t now) {
        if (period_ms_ == 0) return false;
        if (!started_) {
            started_ = true;
            next_ = now + period_ms_;
            return true;
        }
        if (!time_reached(now, next_)) return false;
        const uint32_t late_periods = (now - next_) / period_ms_;
        missed_ += late_periods;
        next_ += (late_periods + 1) * period_ms_;
        return true;
    }

private:
    uint32_t period_ms_;
    uint32_t next_ = 0;
    uint32_t missed_ = 0;
    bool started_ = false;
};

}  // namespace ap
