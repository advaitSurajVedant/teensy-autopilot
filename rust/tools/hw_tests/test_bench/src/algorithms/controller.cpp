#include "algorithms/controller.h"

namespace ap {

namespace {
constexpr float kDegToRad = 0.017453293f;

float clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

uint16_t pick(const uint16_t* ch, int count, int32_t one_based) {
    return (one_based >= 1 && one_based <= count) ? ch[one_based - 1] : 1500;
}
}  // namespace

void StabilizeController::register_params(ParamRegistry& params) {
    params.add_float("stab.max_roll", &config_.max_roll_deg, 5, 80, "max bank angle, deg");
    params.add_float("stab.max_pitch", &config_.max_pitch_deg, 5, 60, "max pitch angle, deg");
    params.add_float("stab.roll_kp", &config_.roll.kp, 0, 10, "roll P");
    params.add_float("stab.roll_ki", &config_.roll.ki, 0, 10, "roll I");
    params.add_float("stab.roll_kd", &config_.roll.kd, 0, 2, "roll D (on gyro)");
    params.add_float("stab.pitch_kp", &config_.pitch.kp, 0, 10, "pitch P");
    params.add_float("stab.pitch_ki", &config_.pitch.ki, 0, 10, "pitch I");
    params.add_float("stab.pitch_kd", &config_.pitch.kd, 0, 2, "pitch D (on gyro)");
}

ControlOutput StabilizeController::update(const VehicleState& s, const PilotInput& pilot, float dt) {
    const float roll_target = pilot.roll * config_.max_roll_deg * kDegToRad;
    const float pitch_target = pilot.pitch * config_.max_pitch_deg * kDegToRad;
    ControlOutput out;
    out.roll = roll_pid_.update(roll_target - s.roll, s.p, dt);
    out.pitch = pitch_pid_.update(pitch_target - s.pitch, s.q, dt);
    out.yaw = pilot.yaw;
    out.throttle = pilot.throttle;
    return out;
}

PilotInput pilot_from_rc(const uint16_t* ch, int count, const StickMapConfig& map, bool valid) {
    PilotInput p;
    p.valid = valid;
    for (int i = 0; i < count && i < 8; ++i) p.raw[i] = ch[i];
    if (!valid) return p;
    p.roll = clamp((pick(ch, count, map.roll_ch) - 1500) / 500.0f, -1, 1);
    p.pitch = clamp((pick(ch, count, map.pitch_ch) - 1500) / 500.0f, -1, 1);
    p.yaw = clamp((pick(ch, count, map.yaw_ch) - 1500) / 500.0f, -1, 1);
    p.throttle = clamp((pick(ch, count, map.throttle_ch) - 1000) / 1000.0f, 0, 1);
    return p;
}

}  // namespace ap
