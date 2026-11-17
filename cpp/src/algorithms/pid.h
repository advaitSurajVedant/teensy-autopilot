// PID with derivative on measurement (no kick on setpoint steps), integrator
// clamping and output limits. Gains live in a config struct so they can be
// tuned live as parameters.
#pragma once

#include <cstdint>

namespace ap {

struct PidGains {
    float kp = 0, ki = 0, kd = 0;
    float i_limit = 0.3f;    // max |integrator contribution|
    float out_limit = 1.0f;  // max |output|
};

class Pid {
public:
    explicit Pid(const PidGains& gains) : gains_(gains) {}

    // error = setpoint - measurement; measurement_rate = d(measurement)/dt, e.g. gyro.
    float update(float error, float measurement_rate, float dt) {
        if (dt <= 0) return last_;
        integral_ += gains_.ki * error * dt;
        integral_ = clamp(integral_, gains_.i_limit);
        last_ = clamp(gains_.kp * error + integral_ - gains_.kd * measurement_rate, gains_.out_limit);
        return last_;
    }

    void reset() {
        integral_ = 0;
        last_ = 0;
    }
    float integral() const { return integral_; }

private:
    static float clamp(float v, float limit) { return v > limit ? limit : (v < -limit ? -limit : v); }

    const PidGains& gains_;
    float integral_ = 0;
    float last_ = 0;
};

}  // namespace ap
