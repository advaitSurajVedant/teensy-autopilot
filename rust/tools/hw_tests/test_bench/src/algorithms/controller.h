// Flight controllers. The state machine says which one runs (ControllerKind);
// app/autopilot.cpp holds one instance of each. To add a controller: implement
// this interface, add a ControllerKind, and point a state at it in flight_rules.cpp.
#pragma once

#include "algorithms/pid.h"
#include "core/params.h"
#include "messages/vehicle.h"

namespace ap {

class Controller {
public:
    virtual ~Controller() = default;
    virtual void register_params(ParamRegistry&) {}
    // Called when this controller becomes active (clear integrators etc.).
    virtual void reset() {}
    virtual ControlOutput update(const VehicleState& state, const PilotInput& pilot, float dt) = 0;
};

// Sticks straight to the surfaces.
class ManualController : public Controller {
public:
    ControlOutput update(const VehicleState&, const PilotInput& pilot, float) override {
        return {pilot.roll, pilot.pitch, pilot.yaw, pilot.throttle};
    }
};

// Throttle cut, surfaces centred.
class FailsafeController : public Controller {
public:
    ControlOutput update(const VehicleState&, const PilotInput&, float) override { return {}; }
};

// Roll/pitch sticks command bank/pitch angles; PID loops hold them.
// Yaw and throttle pass through. NOT flight-tested: tune on the bench first.
struct StabilizeConfig {
    float max_roll_deg = 45;
    float max_pitch_deg = 25;
    PidGains roll{0.8f, 0.1f, 0.05f, 0.2f, 1.0f};
    PidGains pitch{0.8f, 0.1f, 0.05f, 0.2f, 1.0f};
};

class StabilizeController : public Controller {
public:
    explicit StabilizeController(StabilizeConfig& config)
        : config_(config), roll_pid_(config.roll), pitch_pid_(config.pitch) {}

    void register_params(ParamRegistry& params) override;
    void reset() override {
        roll_pid_.reset();
        pitch_pid_.reset();
    }
    ControlOutput update(const VehicleState& state, const PilotInput& pilot, float dt) override;

private:
    StabilizeConfig& config_;
    Pid roll_pid_;
    Pid pitch_pid_;
};

// Converts RC microseconds into normalized sticks.
struct StickMapConfig {
    int32_t roll_ch = 1, pitch_ch = 2, throttle_ch = 3, yaw_ch = 4;  // 1-based
};
PilotInput pilot_from_rc(const uint16_t* channels_us, int count, const StickMapConfig& map, bool valid);

}  // namespace ap
