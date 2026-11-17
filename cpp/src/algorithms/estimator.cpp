#include "algorithms/estimator.h"

#include <cmath>

namespace ap {

namespace {
constexpr float kDegToRad = 0.017453293f;

struct Quat {
    float w, x, y, z;
};

Quat multiply(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat from_euler(float roll, float pitch, float yaw) {
    const float cr = cosf(roll / 2), sr = sinf(roll / 2);
    const float cp = cosf(pitch / 2), sp = sinf(pitch / 2);
    const float cy = cosf(yaw / 2), sy = sinf(yaw / 2);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy};
}
}  // namespace

namespace estimation {

void quaternion_to_euler(float w, float x, float y, float z, float& roll, float& pitch, float& yaw) {
    roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    float s = 2.0f * (w * y - z * x);
    s = s > 1.0f ? 1.0f : (s < -1.0f ? -1.0f : s);
    pitch = asinf(s);
    yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
}

float pressure_altitude(float pressure_pa, float reference_pa) {
    if (pressure_pa <= 0 || reference_pa <= 0) return 0;
    return 44330.0f * (1.0f - powf(pressure_pa / reference_pa, 0.1902949f));
}

}  // namespace estimation

void AhrsEstimator::register_params(ParamRegistry& params) {
    params.add_float("est.mount_roll", &config_.mount_roll_deg, -180, 180, "IMU mounting roll, deg");
    params.add_float("est.mount_pitch", &config_.mount_pitch_deg, -90, 90, "IMU mounting pitch, deg");
    params.add_float("est.mount_yaw", &config_.mount_yaw_deg, -180, 180, "IMU mounting yaw, deg");
    params.add_int("est.gps_min_sats", &config_.gps_min_sats, 4, 20, "satellites for a usable fix");
}

void AhrsEstimator::update(const SensorInputs& in, uint32_t now_ms, VehicleState& out) {
    out.t_ms = now_ms;

    out.attitude_valid = in.imu_ok;
    if (in.imu_ok) {
        // body = sensor * mount^-1 : undo the way the board is mounted in the airframe
        const Quat mount = from_euler(config_.mount_roll_deg * kDegToRad, config_.mount_pitch_deg * kDegToRad,
                                      config_.mount_yaw_deg * kDegToRad);
        const Quat mount_inv{mount.w, -mount.x, -mount.y, -mount.z};
        const Quat q = multiply({in.imu.qw, in.imu.qx, in.imu.qy, in.imu.qz}, mount_inv);
        estimation::quaternion_to_euler(q.w, q.x, q.y, q.z, out.roll, out.pitch, out.yaw);
        // Rotate the gyro vector the same way (rates are a vector: v_body = mount * v_sensor * mount^-1).
        const Quat v{0, in.imu.gx, in.imu.gy, in.imu.gz};
        const Quat r = multiply(multiply(mount, v), mount_inv);
        out.p = r.x;
        out.q = r.y;
        out.r = r.z;
    }

    out.altitude_valid = in.baro_ok;
    if (in.baro_ok && in.baro_fresh) {
        if (reference_pa_ <= 0) reference_pa_ = in.baro.pressure_pa;
        out.alt_m = estimation::pressure_altitude(in.baro.pressure_pa, reference_pa_);
    }

    out.airspeed_valid = in.air_ok;
    if (in.air_ok) out.airspeed_mps = in.air.airspeed_mps;

    out.gps_valid = in.gps_ok && in.gps.fix > 0 && in.gps.satellites >= config_.gps_min_sats;
    if (out.gps_valid) {
        out.lat_deg = in.gps.lat_deg;
        out.lon_deg = in.gps.lon_deg;
        out.gps_alt_m = in.gps.alt_m;
        out.groundspeed_mps = in.gps.speed_mps;
        out.course_deg = in.gps.course_deg;
    }
}

}  // namespace ap
