#include "state_machine/event_detector.h"

namespace ap {

void EventDetector::request(Event e) {
    if (pending_count_ < kMaxEvents) pending_[pending_count_++] = e;
}

int EventDetector::update(const RcSample& rc, uint32_t rc_age_ms, bool sensors_ready, bool attitude_ok,
                          Conditions& c, Event* events) {
    int n = 0;
    auto emit = [&](Event e) {
        if (n < kMaxEvents) events[n++] = e;
    };

    c.sensors_ready = sensors_ready;
    c.attitude_ok = attitude_ok;
    c.rc_ok = rc_age_ms <= static_cast<uint32_t>(config_.timeout_ms);
    c.throttle_low = c.rc_ok && channel(rc, config_.throttle_ch) <= config_.throttle_low_us;

    if (!booted_) {
        booted_ = true;
        emit(Event::BootDone);
    }
    if (sensors_ready != sensors_ready_) {
        sensors_ready_ = sensors_ready;
        emit(sensors_ready ? Event::SensorsReady : Event::SensorsLost);
    }
    if (c.rc_ok != rc_ok_) {
        rc_ok_ = c.rc_ok;
        emit(c.rc_ok ? Event::RcRestored : Event::RcLost);
        if (!c.rc_ok) can_arm_ = false;
    }

    if (c.rc_ok) {
        const uint16_t arm = channel(rc, config_.arm_ch);
        if (arm <= config_.switch_low_us) {
            const bool moved = arm_switch_ != 0;
            if (moved || (disarm_pending_ && c.throttle_low)) {
                emit(Event::DisarmRequest);
                disarm_pending_ = !c.throttle_low;
            }
            arm_switch_ = 0;
            can_arm_ = true;
        } else if (arm >= config_.switch_high_us) {
            if (can_arm_ && arm_switch_ == 0) emit(Event::ArmRequest);
            arm_switch_ = 1;
            disarm_pending_ = false;
        }

        const uint16_t mode = channel(rc, config_.mode_ch);
        emit(mode >= 1500 ? Event::SelectStabilize : Event::SelectManual);
    }

    for (int i = 0; i < pending_count_; ++i) emit(pending_[i]);
    pending_count_ = 0;
    return n;
}

}  // namespace ap
