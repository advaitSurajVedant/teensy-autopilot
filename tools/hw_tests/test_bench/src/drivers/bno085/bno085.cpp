#include "drivers/bno085/bno085.h"

#ifdef ARDUINO

#include <Wire.h>

#include "core/time.h"

namespace ap {

namespace {
constexpr uint32_t kRetryMs = 1000;
}

void Bno085::register_params(ParamRegistry& params) {
    params.add_int("imu.rate_hz", &config_.rate_hz, 1, 400, "report rate", kParamRestartDevice);
    params.add_int("imu.game_rot", &config_.game_rotation, 0, 1, "1 = no magnetometer", kParamRestartDevice);
    params.add_int("imu.timeout_ms", &config_.timeout_ms, 100, 10000, "re-init when silent");
}

bool Bno085::enable_reports() {
    const uint32_t interval_us = 1000000UL / static_cast<uint32_t>(config_.rate_hz);
    const sh2_SensorId_t rotation = config_.game_rotation ? SH2_GAME_ROTATION_VECTOR : SH2_ROTATION_VECTOR;
    // A mode change must stop the old stream; otherwise both quaternion types
    // remain active and publish twice at different fusion semantics.
    const sh2_SensorId_t inactive = config_.game_rotation ? SH2_ROTATION_VECTOR : SH2_GAME_ROTATION_VECTOR;
    return sensor_.enableReport(inactive, 0) && sensor_.enableReport(rotation, interval_us) &&
           sensor_.enableReport(SH2_GYROSCOPE_CALIBRATED, interval_us);
}

void Bno085::begin(uint32_t now_ms) {
    health_.starting(now_ms);
    retry_at_ms_ = now_ms;
    if (initialized_) {
        reconfigure_ = true;  // already talking: just apply the new settings
        last_report_ms_ = now_ms;
    }
}

bool Bno085::open_sensor() {
    // Adafruit's library keeps one SH-2/SHTP session (MAX_INSTANCES = 1) and
    // begin_I2C() opens a new one without closing the old one, so every
    // re-init after the first would fail. Close ours first.
    if (opened_) {
        sh2_close();
        opened_ = false;
    }
    // Only try when the chip answers. Then a failed begin_I2C() means the session
    // was opened but the product-ID query failed, so it must be closed next time.
    Wire.beginTransmission(static_cast<uint8_t>(config_.address));
    if (Wire.endTransmission() != 0) return false;
    opened_ = true;
    return sensor_.begin_I2C(static_cast<uint8_t>(config_.address), &Wire) && enable_reports();
}

void Bno085::poll(uint32_t now_ms) {
    if (!initialized_) {
        if (!time_reached(now_ms, retry_at_ms_)) return;
        initialized_ = open_sensor();
        if (!initialized_) {
            health_.fault(now_ms);
            retry_at_ms_ = now_ms + kRetryMs;
            return;
        }
        last_report_ms_ = now_ms;
        return;
    }

    if (reconfigure_) {
        reconfigure_ = false;
        if (!enable_reports()) {
            initialized_ = false;  // fall back to a full re-init
            retry_at_ms_ = now_ms;
            return;
        }
    }

    if (sensor_.wasReset()) {  // sensor rebooted itself: its reports are off again
        ++resets_;
        if (!enable_reports()) {
            initialized_ = false;
            health_.fault(now_ms);
            retry_at_ms_ = now_ms + kRetryMs;
            return;
        }
    }

    // Drain everything that is queued (bounded so one poll can't run forever).
    sh2_SensorValue_t value;
    for (int n = 0; n < 8 && sensor_.getSensorEvent(&value); ++n) {
        last_report_ms_ = now_ms;
        if (value.sensorId == SH2_GYROSCOPE_CALIBRATED) {
            gyro_[0] = value.un.gyroscope.x;
            gyro_[1] = value.un.gyroscope.y;
            gyro_[2] = value.un.gyroscope.z;
        } else if (value.sensorId == SH2_ROTATION_VECTOR || value.sensorId == SH2_GAME_ROTATION_VECTOR) {
            // Ignore queued reports from the previous mode while configuration settles.
            const auto selected = config_.game_rotation ? SH2_GAME_ROTATION_VECTOR : SH2_ROTATION_VECTOR;
            if (value.sensorId != selected) continue;
            // Both reports carry the same quaternion fields (rotation vector adds an accuracy).
            float w, x, y, z;
            if (value.sensorId == SH2_ROTATION_VECTOR) {
                w = value.un.rotationVector.real;
                x = value.un.rotationVector.i;
                y = value.un.rotationVector.j;
                z = value.un.rotationVector.k;
            } else {
                w = value.un.gameRotationVector.real;
                x = value.un.gameRotationVector.i;
                y = value.un.gameRotationVector.j;
                z = value.un.gameRotationVector.k;
            }
            const float norm2 = w * w + x * x + y * y + z * z;
            if (!(norm2 > 0.81f && norm2 < 1.21f)) {  // also rejects NaN
                health_.error(now_ms);
                continue;
            }
            ImuSample s;
            s.t_ms = now_ms;
            s.qw = w;
            s.qx = x;
            s.qy = y;
            s.qz = z;
            s.gx = gyro_[0];
            s.gy = gyro_[1];
            s.gz = gyro_[2];
            s.accuracy = value.status & 0x03;
            publish(s);
        }
    }

    if (elapsed(now_ms, last_report_ms_) > static_cast<uint32_t>(config_.timeout_ms)) {
        initialized_ = false;  // silent too long: re-initialize
        health_.fault(now_ms);
        retry_at_ms_ = now_ms;
    }
}

}  // namespace ap

#endif  // ARDUINO
