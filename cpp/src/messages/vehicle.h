// Data passed between the estimator, controllers, mixer and telemetry.
#pragma once

#include <cstdint>

#include "core/log_line.h"

namespace ap {

// Best estimate of the vehicle's state. Angles in radians, rates in rad/s.
struct VehicleState {
    static constexpr const char* kStream = "est";
    static constexpr const char* kFields = "roll_deg,pitch_deg,yaw_deg,p_dps,q_dps,r_dps,alt_m,airspeed_mps,att_ok,alt_ok,air_ok,gps_ok";
    uint32_t t_ms = 0;
    float roll = 0, pitch = 0, yaw = 0;
    float p = 0, q = 0, r = 0;
    float alt_m = 0;  // barometric, relative to the reference set at boot/arming
    float airspeed_mps = 0;
    double lat_deg = 0, lon_deg = 0;
    float gps_alt_m = 0, groundspeed_mps = 0, course_deg = 0;
    bool attitude_valid = false, altitude_valid = false, airspeed_valid = false, gps_valid = false;

    void log(LogLine& l) const {
        constexpr float kDeg = 57.29578f;
        l.start(kStream, t_ms).f(roll * kDeg, 2).f(pitch * kDeg, 2).f(yaw * kDeg, 2).f(p * kDeg, 1).f(q * kDeg, 1)
            .f(r * kDeg, 1).f(alt_m, 2).f(airspeed_mps, 2).u(attitude_valid).u(altitude_valid).u(airspeed_valid)
            .u(gps_valid);
    }
};

// Pilot sticks, normalized. Roll/pitch/yaw -1..1, throttle 0..1.
struct PilotInput {
    float roll = 0, pitch = 0, yaw = 0, throttle = 0;
    uint16_t raw[8] = {};  // original microseconds, for RC passthrough channels
    bool valid = false;
};

// What the controller wants from the airframe, normalized like PilotInput.
struct ControlOutput {
    float roll = 0, pitch = 0, yaw = 0, throttle = 0;
};

// Published by the control task for telemetry/logging.
struct ControlStatus {
    static constexpr const char* kStream = "ctrl";
    static constexpr const char* kFields = "state,armed,roll_cmd,pitch_cmd,yaw_cmd,thr_cmd,loop_us,missed";
    uint32_t t_ms = 0;
    uint8_t state = 0;
    bool armed = false;
    ControlOutput out;
    uint32_t loop_us = 0;
    uint32_t missed = 0;
    void log(LogLine& l, const char* state_name) const {
        l.start(kStream, t_ms).s(state_name).u(armed).f(out.roll, 3).f(out.pitch, 3).f(out.yaw, 3)
            .f(out.throttle, 3).u(loop_us).u(missed);
    }
};

}  // namespace ap
