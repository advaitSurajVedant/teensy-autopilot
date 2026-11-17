// Servo/ESC pulse outputs on the actuator header (12 channels).
//
// All channels share one frame rate (they share hardware timers). A channel is
// either off (pin held low, no pulses) or outputting a pulse width in
// microseconds. Clamping to each channel's min/max is the mixer's job; this
// driver only enforces an absolute 500..2500 us sanity window.
#pragma once

#include <cstdint>

#include "config/board_pins.h"

namespace ap {

namespace servo {
constexpr uint16_t kAbsoluteMinUs = 500;
constexpr uint16_t kAbsoluteMaxUs = 2500;
constexpr int kResolutionBits = 15;
// Duty-cycle count for a pulse width at a frame rate (pure, unit tested).
uint32_t pulse_to_duty(uint16_t pulse_us, uint32_t rate_hz, int resolution_bits = kResolutionBits);
}  // namespace servo

class ServoOutputs {
public:
    static constexpr int kChannels = board::kServoChannels;

    // Sets every pin low and configures the timers. Outputs start off.
    void begin(uint32_t rate_hz);
    // Stop pulses on all channels and hold the pins low.
    void all_off();
    // Pulse width for one channel (0-based). Returns false if out of range.
    bool write(int channel, uint16_t pulse_us);
    void off(int channel);

    uint16_t pulse(int channel) const { return (channel >= 0 && channel < kChannels) ? pulse_us_[channel] : 0; }
    uint32_t rate_hz() const { return rate_hz_; }

private:
    uint32_t rate_hz_ = 50;
    uint16_t pulse_us_[kChannels] = {};  // 0 = off
};

}  // namespace ap
