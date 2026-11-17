// The whole flight-control pipeline for one cycle, with no RTOS or hardware:
//
//   sensors -> estimator -> event detector -> state machine -> controller -> mixer -> pulses
//
// The control task calls step() at a fixed rate; unit tests call it directly.
#pragma once

#include <cstdint>

#include "algorithms/controller.h"
#include "algorithms/estimator.h"
#include "algorithms/mixer.h"
#include "core/params.h"
#include "messages/samples.h"
#include "messages/vehicle.h"
#include "state_machine/event_detector.h"
#include "state_machine/state_machine.h"

namespace ap {

struct FlightConfig {
    int32_t loop_hz = 100;
    int32_t require_airspeed = 1;  // airspeed sensor needed before arming
    int32_t require_gps = 0;       // GPS fix needed before arming (off for bench work)
    int32_t console_arm = 0;       // allow "arm" from the USB console (bench only!)
    RcMapConfig rc;
    StickMapConfig sticks;
    AhrsEstimatorConfig estimator;
    StabilizeConfig stabilize;
    MixerConfig mixer;
};

// One state change (or refused arm/disarm), for the "state" log stream.
struct StateEvent {
    static constexpr const char* kStream = "state";
    static constexpr const char* kFields = "from,event,to,result";
    FlightState from, to;
    Event event;
    bool accepted;
};

class FlightCore {
public:
    static constexpr int kMaxStateEvents = 4;

    struct Output {
        uint16_t pulses[MixerConfig::kChannels] = {};
        VehicleState state;
        ControlStatus status;
        PilotInput pilot;
        StateEvent changes[kMaxStateEvents];
        int change_count = 0;
    };

    explicit FlightCore(FlightConfig& config);

    void register_params(ParamRegistry& params);
    // Arm/disarm etc. from the console or a ground station. Not thread-safe:
    // the control task should drain a queue into this.
    void request(Event e) { detector_.request(e); }

    void step(const SensorInputs& in, const RcSample& rc, uint32_t rc_age_ms, uint32_t now_ms, Output& out);

    FlightState state() const { return machine_.state(); }
    Estimator& estimator() { return estimator_; }

private:
    Controller* controller_for(ControllerKind kind);

    FlightConfig& config_;
    AhrsEstimator estimator_;
    EventDetector detector_;
    StateMachine machine_;
    ManualController manual_;
    StabilizeController stabilize_;
    FailsafeController failsafe_;
    Mixer mixer_;
    VehicleState state_;
    uint32_t last_step_ms_ = 0;
};

void log_state_event(const StateEvent& e, uint32_t t_ms, LogLine& line);

}  // namespace ap
