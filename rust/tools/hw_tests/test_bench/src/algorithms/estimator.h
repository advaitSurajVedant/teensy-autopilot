// State estimation. The interface is what the rest of the code depends on;
// swap in a better estimator (EKF, complementary filter...) by implementing it
// and changing one line in app/autopilot.cpp.
#pragma once

#include <cstdint>

#include "core/params.h"
#include "messages/samples.h"
#include "messages/vehicle.h"

namespace ap {

// Latest sensor data handed to the estimator each cycle. `*_fresh` says the
// sample arrived since the previous cycle; `*_ok` says the device is healthy.
struct SensorInputs {
    ImuSample imu;
    bool imu_ok = false;
    BaroSample baro;
    bool baro_ok = false, baro_fresh = false;
    AirspeedSample air;
    bool air_ok = false;
    GpsSample gps;
    bool gps_ok = false;
    RangeSample range;
    bool range_ok = false;
};

class Estimator {
public:
    virtual ~Estimator() = default;
    virtual void register_params(ParamRegistry&) {}
    virtual void update(const SensorInputs& in, uint32_t now_ms, VehicleState& out) = 0;
    // Called on arming: make altitude relative to here.
    virtual void reset_altitude_reference() {}
};

namespace estimation {
void quaternion_to_euler(float w, float x, float y, float z, float& roll, float& pitch, float& yaw);
float pressure_altitude(float pressure_pa, float reference_pa);
}  // namespace estimation

// V0 estimator: trusts the BNO085's own fusion for attitude, uses barometric
// altitude and the airspeed sensor directly. Sensor mounting is corrected with
// a fixed roll/pitch/yaw rotation (est.mount_*).
struct AhrsEstimatorConfig {
    float mount_roll_deg = 0, mount_pitch_deg = 0, mount_yaw_deg = 0;
    int32_t gps_min_sats = 6;
};

class AhrsEstimator : public Estimator {
public:
    explicit AhrsEstimator(AhrsEstimatorConfig& config) : config_(config) {}
    void register_params(ParamRegistry& params) override;
    void update(const SensorInputs& in, uint32_t now_ms, VehicleState& out) override;
    void reset_altitude_reference() override { reference_pa_ = 0; }

private:
    AhrsEstimatorConfig& config_;
    float reference_pa_ = 0;
};

}  // namespace ap
