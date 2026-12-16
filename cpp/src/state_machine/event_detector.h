// Turns this cycle's inputs into state-machine events.
//
// Edge-triggered: boot, sensors ready/lost, RC lost/restored, arm switch flips.
// Level-triggered: the mode switch (sent every cycle; the table ignores it when
// it doesn't apply). External requests (console, ground station) are queued with
// request().
//
// Arming needs the switch to be *moved* up while RC is there. Disarming only needs
// it to be down: it counts if it was moved while RC was lost, and a disarm refused
// because the throttle was up is sent again once the throttle is down.
#pragma once

#include <cstdint>

#include "messages/samples.h"
#include "state_machine/state_machine.h"

namespace ap {

struct RcMapConfig {
    int32_t throttle_ch = 3;    // 1-based RC channel numbers
    int32_t arm_ch = 5;
    int32_t mode_ch = 6;
    int32_t timeout_ms = 500;   // RC considered lost after this
    int32_t throttle_low_us = 1100;
    int32_t switch_high_us = 1700;
    int32_t switch_low_us = 1300;
};

class EventDetector {
public:
    static constexpr int kMaxEvents = 8;

    explicit EventDetector(const RcMapConfig& config) : config_(config) {}

    // Queue an external event (thread-safety is the caller's job).
    void request(Event e);

    // Computes conditions + events for this cycle. `rc_age_ms` is time since the last RC frame
    // (any large value if never received). Returns the number of events written.
    int update(const RcSample& rc, uint32_t rc_age_ms, bool sensors_ready, bool attitude_ok,
               Conditions& conditions, Event* events);

    static uint16_t channel(const RcSample& rc, int32_t one_based) {
        return (one_based >= 1 && one_based <= RcSample::kChannels) ? rc.ch[one_based - 1] : 0;
    }

private:
    const RcMapConfig& config_;
    bool booted_ = false;
    bool sensors_ready_ = false;
    bool rc_ok_ = false;
    int8_t arm_switch_ = -1;       // where it was last seen: -1 never, 0 low, 1 high
    bool can_arm_ = false;         // seen low since RC (re)appeared, so moving it up arms
    bool disarm_pending_ = false;  // went down with the throttle up, so that disarm was refused
    Event pending_[kMaxEvents] = {};
    int pending_count_ = 0;
};

}  // namespace ap
