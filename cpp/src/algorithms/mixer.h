// Maps controller outputs onto the 12 actuator channels.
//
// Each channel has a *function* (what it drives) plus min/trim/max/reverse and
// the pulse it gets while disarmed. Change the airframe by changing these
// parameters (out1.func, out1.min, ...) - no code changes needed.
#pragma once

#include <cstdint>

#include "core/params.h"
#include "messages/vehicle.h"

namespace ap {

enum class ChannelFunction : int32_t {
    None = 0,      // no pulses at all
    Aileron = 1,
    Elevator = 2,
    Throttle = 3,
    Rudder = 4,
    ElevonLeft = 5,   // pitch + roll
    ElevonRight = 6,  // pitch - roll
    VtailLeft = 7,    // pitch + yaw
    VtailRight = 8,   // pitch - yaw
    RcPassthrough1 = 11,  // 11..18: copy RC channel 1..8 as-is
    RcPassthrough8 = 18,
};

struct OutputChannelConfig {
    int32_t function = 0;
    int32_t min_us = 1000;
    int32_t trim_us = 1500;
    int32_t max_us = 2000;
    int32_t reverse = 0;
    int32_t disarmed_us = 0;  // 0 = no pulses while disarmed
};

struct MixerConfig {
    static constexpr int kChannels = 12;
    OutputChannelConfig ch[kChannels];
    MixerConfig();  // V0 defaults: 1 aileron, 2 elevator, 3 throttle, 4 rudder
};

class Mixer {
public:
    explicit Mixer(MixerConfig& config) : config_(config) {}
    void register_params(ParamRegistry& params);

    // Pulse widths for every channel; 0 means "off" (no pulses).
    void mix(const ControlOutput& out, const PilotInput& pilot, bool armed,
             uint16_t (&pulses)[MixerConfig::kChannels]) const;

    // One channel, exposed for tests.
    uint16_t channel_pulse(int ch, const ControlOutput& out, const PilotInput& pilot, bool armed) const;

private:
    MixerConfig& config_;
    char names_[MixerConfig::kChannels][6][16] = {};  // storage for "outN.xxx" names
};

}  // namespace ap
