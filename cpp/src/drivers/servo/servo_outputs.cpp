#include "drivers/servo/servo_outputs.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif

namespace ap {

namespace servo {
uint32_t pulse_to_duty(uint16_t pulse_us, uint32_t rate_hz, int resolution_bits) {
    const uint64_t full_scale = (1ULL << resolution_bits);
    const uint64_t duty = static_cast<uint64_t>(pulse_us) * rate_hz * full_scale / 1000000ULL;
    return static_cast<uint32_t>(duty >= full_scale ? full_scale - 1 : duty);
}
}  // namespace servo

#ifdef ARDUINO

void ServoOutputs::begin(uint32_t rate_hz) {
    rate_hz_ = rate_hz;
    analogWriteResolution(servo::kResolutionBits);
    for (int ch = 0; ch < kChannels; ++ch) {
        const uint8_t pin = board::kServoPins[ch];
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
        analogWriteFrequency(pin, static_cast<float>(rate_hz));
        pulse_us_[ch] = 0;
    }
}

void ServoOutputs::off(int channel) {
    if (channel < 0 || channel >= kChannels) return;
    const uint8_t pin = board::kServoPins[channel];
    analogWrite(pin, 0);
    digitalWrite(pin, LOW);
    pulse_us_[channel] = 0;
}

void ServoOutputs::all_off() {
    for (int ch = 0; ch < kChannels; ++ch) off(ch);
}

bool ServoOutputs::write(int channel, uint16_t pulse_us) {
    if (channel < 0 || channel >= kChannels) return false;
    if (pulse_us < servo::kAbsoluteMinUs || pulse_us > servo::kAbsoluteMaxUs) return false;
    if (pulse_us == pulse_us_[channel]) return true;
    analogWrite(board::kServoPins[channel], servo::pulse_to_duty(pulse_us, rate_hz_));
    pulse_us_[channel] = pulse_us;
    return true;
}

#else  // host build: record values only, so the mixer/control code links in tests

void ServoOutputs::begin(uint32_t rate_hz) {
    rate_hz_ = rate_hz;
    all_off();
}
void ServoOutputs::off(int channel) {
    if (channel >= 0 && channel < kChannels) pulse_us_[channel] = 0;
}
void ServoOutputs::all_off() {
    for (int ch = 0; ch < kChannels; ++ch) off(ch);
}
bool ServoOutputs::write(int channel, uint16_t pulse_us) {
    if (channel < 0 || channel >= kChannels) return false;
    if (pulse_us < servo::kAbsoluteMinUs || pulse_us > servo::kAbsoluteMaxUs) return false;
    pulse_us_[channel] = pulse_us;
    return true;
}

#endif

}  // namespace ap
