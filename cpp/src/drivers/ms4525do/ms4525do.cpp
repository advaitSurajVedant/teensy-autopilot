#include "drivers/ms4525do/ms4525do.h"

#include <cmath>

namespace ap {

namespace {
constexpr float kPaPerPsi = 6894.757f;
constexpr float kCounts = 16383.0f;  // 14-bit bridge output
}  // namespace

namespace ms4525 {

Raw decode(const uint8_t b[4], const Ms4525Config& config) {
    Raw r;
    r.status = static_cast<Status>(b[0] >> 6);
    const uint16_t bridge = static_cast<uint16_t>(((b[0] & 0x3F) << 8) | b[1]);
    const uint16_t temp = static_cast<uint16_t>((b[2] << 3) | (b[3] >> 5));
    const float low = config.output_type == 1 ? 0.05f : 0.10f;
    const float span = config.output_type == 1 ? 0.90f : 0.80f;
    const float p_min = -config.range_psi * kPaPerPsi;
    const float p_max = config.range_psi * kPaPerPsi;
    float pa = (static_cast<float>(bridge) - low * kCounts) * (p_max - p_min) / (span * kCounts) + p_min;
    if (config.reverse) pa = -pa;
    r.pressure_pa = pa;
    r.temp_c = static_cast<float>(temp) * 200.0f / 2047.0f - 50.0f;
    return r;
}

float airspeed_from_pressure(float diff_pa, float density) {
    if (diff_pa <= 0.0f || density <= 0.0f) return 0.0f;
    return sqrtf(2.0f * diff_pa / density);
}

}  // namespace ms4525

void Ms4525do::register_params(ParamRegistry& params) {
    params.add_float("air.range_psi", &config_.range_psi, 0.1f, 15.0f, "sensor full scale, psi");
    params.add_int("air.type", &config_.output_type, 0, 1, "0 = type A, 1 = type B");
    params.add_int("air.period_ms", &config_.period_ms, 5, 1000, "read interval");
    params.add_float("air.zero_pa", &config_.zero_pa, -500.0f, 500.0f, "offset, 0 = auto at startup");
    params.add_int("air.reverse", &config_.reverse, 0, 1, "1 = tubes swapped");
    params.add_float("air.density", &config_.air_density, 0.5f, 1.5f, "kg/m^3 for airspeed");
}

void Ms4525do::begin(uint32_t now_ms) {
    health_.starting(now_ms);
    timer_.set_period(static_cast<uint32_t>(config_.period_ms));
    zero_count_ = 0;
    zero_sum_ = 0;
}

void Ms4525do::poll(uint32_t now_ms) {
    timer_.set_period(static_cast<uint32_t>(config_.period_ms));
    if (!timer_.ready(now_ms)) return;

    uint8_t bytes[4];
    if (!bus_.read(static_cast<uint8_t>(config_.address), bytes, 4)) {
        health_.error(now_ms);
        return;
    }
    const ms4525::Raw raw = ms4525::decode(bytes, config_);
    if (raw.status == ms4525::Status::Stale) return;  // no new measurement yet
    if (raw.status != ms4525::Status::Normal) {
        health_.error(now_ms);
        return;
    }

    // Startup zeroing: average the first readings, then use them as the offset.
    if (config_.zero_pa == 0.0f && zero_count_ < config_.zero_samples) {
        zero_sum_ += raw.pressure_pa;
        if (++zero_count_ == config_.zero_samples) {
            config_.zero_pa = static_cast<float>(zero_sum_ / zero_count_);
            if (config_.zero_pa == 0.0f) config_.zero_pa = 1e-6f;  // keep "zeroed" true
        }
        return;
    }

    AirspeedSample s;
    s.t_ms = now_ms;
    s.diff_pa = raw.pressure_pa - config_.zero_pa;
    s.temp_c = raw.temp_c;
    s.airspeed_mps = ms4525::airspeed_from_pressure(s.diff_pa, config_.air_density);
    publish(s);
}

}  // namespace ap
