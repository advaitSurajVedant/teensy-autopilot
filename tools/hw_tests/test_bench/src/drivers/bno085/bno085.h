// BNO085 AHRS over I2C, using Adafruit's BNO08x library (which wraps the
// vendor's SH-2 code). We enable two reports:
//   * rotation vector (or game rotation vector, no magnetometer) -> quaternion
//   * calibrated gyroscope -> body rates
// One ImuSample is published per rotation-vector report, carrying the latest gyro.
//
// begin() after the first start only re-sends the report settings (that's how a
// rate change is applied), and falls back to a full re-init if that fails. If the
// sensor resets itself, reports are re-enabled. If nothing arrives for
// `timeout_ms`, the driver re-initializes the sensor. Note that initialization
// blocks the I2C task for a few hundred ms (inside Adafruit's begin_I2C).
#pragma once

#include <cstdint>

#include "drivers/device.h"
#include "messages/samples.h"

#ifdef ARDUINO
#include <Adafruit_BNO08x.h>
#endif

namespace ap {

struct Bno085Config {
    int32_t address = 0x4A;     // 0x4A (Adafruit default) or 0x4B
    int32_t rate_hz = 100;      // report rate for both reports
    int32_t game_rotation = 0;  // 1 = game rotation vector (gyro+accel only, no magnetometer)
    int32_t timeout_ms = 1000;  // re-init if silent this long
};

class Bno085 : public Sensor<ImuSample> {
public:
    explicit Bno085(Bno085Config& config) : Sensor("imu"), config_(config) {}

    void begin(uint32_t now_ms) override;
    void poll(uint32_t now_ms) override;
    void register_params(ParamRegistry& params) override;
    uint32_t stale_after_ms() const override { return 100; }

    uint32_t resets_seen() const { return resets_; }

private:
    bool open_sensor();
    bool enable_reports();

    Bno085Config& config_;
    bool initialized_ = false;
    bool opened_ = false;        // SH-2 session open (the library allows only one)
    bool reconfigure_ = false;   // re-send report settings on the next poll
    uint32_t last_report_ms_ = 0;
    uint32_t retry_at_ms_ = 0;
    uint32_t resets_ = 0;
    float gyro_[3] = {0, 0, 0};
#ifdef ARDUINO
    Adafruit_BNO08x sensor_;
#endif
};

}  // namespace ap
