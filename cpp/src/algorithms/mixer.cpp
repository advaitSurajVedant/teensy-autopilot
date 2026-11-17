#include "algorithms/mixer.h"

#include <cstdio>

namespace ap {

namespace {
float clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// -1..1 -> pulse, asymmetric around trim so min/trim/max are always hit exactly.
uint16_t to_pulse(float v, const OutputChannelConfig& c) {
    v = clamp(v, -1, 1);
    if (c.reverse) v = -v;
    const float us = v >= 0 ? c.trim_us + v * (c.max_us - c.trim_us) : c.trim_us + v * (c.trim_us - c.min_us);
    return static_cast<uint16_t>(us + 0.5f);
}
}  // namespace

MixerConfig::MixerConfig() {
    ch[0].function = static_cast<int32_t>(ChannelFunction::Aileron);
    ch[0].disarmed_us = 1500;
    ch[1].function = static_cast<int32_t>(ChannelFunction::Elevator);
    ch[1].disarmed_us = 1500;
    ch[2].function = static_cast<int32_t>(ChannelFunction::Throttle);
    ch[2].disarmed_us = 1000;  // ESC sees "motor off" while disarmed
    ch[3].function = static_cast<int32_t>(ChannelFunction::Rudder);
    ch[3].disarmed_us = 1500;
}

void Mixer::register_params(ParamRegistry& params) {
    static const char* const kSuffix[6] = {"func", "min", "trim", "max", "rev", "disarm"};
    for (int i = 0; i < MixerConfig::kChannels; ++i) {
        OutputChannelConfig& c = config_.ch[i];
        int32_t* fields[6] = {&c.function, &c.min_us, &c.trim_us, &c.max_us, &c.reverse, &c.disarmed_us};
        const int32_t lo[6] = {0, 800, 800, 800, 0, 0};
        const int32_t hi[6] = {18, 2200, 2200, 2200, 1, 2200};
        for (int k = 0; k < 6; ++k) {
            snprintf(names_[i][k], sizeof(names_[i][k]), "out%d.%s", i + 1, kSuffix[k]);
            params.add_int(names_[i][k], fields[k], lo[k], hi[k], "actuator channel");
        }
    }
}

uint16_t Mixer::channel_pulse(int i, const ControlOutput& out, const PilotInput& pilot, bool armed) const {
    const OutputChannelConfig& c = config_.ch[i];
    const auto f = static_cast<ChannelFunction>(c.function);
    if (f == ChannelFunction::None) return 0;
    if (!armed) return static_cast<uint16_t>(c.disarmed_us);

    switch (f) {
        case ChannelFunction::Aileron: return to_pulse(out.roll, c);
        case ChannelFunction::Elevator: return to_pulse(out.pitch, c);
        case ChannelFunction::Rudder: return to_pulse(out.yaw, c);
        case ChannelFunction::Throttle: {
            const float t = clamp(out.throttle, 0, 1);
            return static_cast<uint16_t>(c.min_us + t * (c.max_us - c.min_us) + 0.5f);
        }
        case ChannelFunction::ElevonLeft: return to_pulse(out.pitch + out.roll, c);
        case ChannelFunction::ElevonRight: return to_pulse(out.pitch - out.roll, c);
        case ChannelFunction::VtailLeft: return to_pulse(out.pitch + out.yaw, c);
        case ChannelFunction::VtailRight: return to_pulse(out.pitch - out.yaw, c);
        default: break;
    }
    if (c.function >= static_cast<int32_t>(ChannelFunction::RcPassthrough1) &&
        c.function <= static_cast<int32_t>(ChannelFunction::RcPassthrough8)) {
        const uint16_t us = pilot.raw[c.function - static_cast<int32_t>(ChannelFunction::RcPassthrough1)];
        if (us == 0) return static_cast<uint16_t>(c.trim_us);
        return static_cast<uint16_t>(clamp(us, static_cast<float>(c.min_us), static_cast<float>(c.max_us)));
    }
    return 0;  // unknown function number: safest is no pulses
}

void Mixer::mix(const ControlOutput& out, const PilotInput& pilot, bool armed,
                uint16_t (&pulses)[MixerConfig::kChannels]) const {
    for (int i = 0; i < MixerConfig::kChannels; ++i) pulses[i] = channel_pulse(i, out, pilot, armed);
}

}  // namespace ap
