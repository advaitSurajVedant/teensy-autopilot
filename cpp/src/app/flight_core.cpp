#include "app/flight_core.h"

namespace ap {

FlightCore::FlightCore(FlightConfig& config)
    : config_(config),
      estimator_(config.estimator),
      detector_(config.rc),
      stabilize_(config.stabilize),
      mixer_(config.mixer) {}

void FlightCore::register_params(ParamRegistry& params) {
    params.add_int("sys.loop_hz", &config_.loop_hz, 20, 400, "control loop rate", kParamReboot);
    params.add_int("sys.req_air", &config_.require_airspeed, 0, 1, "airspeed needed to arm");
    params.add_int("sys.req_gps", &config_.require_gps, 0, 1, "GPS fix needed to arm");
    params.add_int("sys.console_arm", &config_.console_arm, 0, 1, "allow arm from USB console");
    params.add_int("rc.thr_ch", &config_.rc.throttle_ch, 1, 8, "throttle channel");
    params.add_int("rc.arm_ch", &config_.rc.arm_ch, 1, 8, "arm switch channel");
    params.add_int("rc.mode_ch", &config_.rc.mode_ch, 1, 8, "mode switch channel");
    params.add_int("rc.timeout_ms", &config_.rc.timeout_ms, 100, 5000, "RC lost after");
    params.add_int("rc.thr_low_us", &config_.rc.throttle_low_us, 900, 1300, "throttle 'low' below");
    params.add_int("rc.roll_ch", &config_.sticks.roll_ch, 1, 8, "roll stick channel");
    params.add_int("rc.pitch_ch", &config_.sticks.pitch_ch, 1, 8, "pitch stick channel");
    params.add_int("rc.yaw_ch", &config_.sticks.yaw_ch, 1, 8, "yaw stick channel");
    // The throttle stick for control and for the arming check is the same channel.
    estimator_.register_params(params);
    stabilize_.register_params(params);
    mixer_.register_params(params);
}

Controller* FlightCore::controller_for(ControllerKind kind) {
    switch (kind) {
        case ControllerKind::Manual: return &manual_;
        case ControllerKind::Stabilize: return &stabilize_;
        case ControllerKind::Failsafe: return &failsafe_;
        case ControllerKind::None: break;
    }
    return nullptr;
}

void FlightCore::step(const SensorInputs& in, const RcSample& rc, uint32_t rc_age_ms, uint32_t now_ms, Output& out) {
    const float dt = last_step_ms_ == 0 ? 0.0f : static_cast<float>(now_ms - last_step_ms_) / 1000.0f;
    last_step_ms_ = now_ms;

    // 1. Estimate
    estimator_.update(in, now_ms, state_);

    // 2. Events -> state machine
    const bool sensors_ready = in.imu_ok && in.baro_ok && (!config_.require_airspeed || in.air_ok) &&
                               (!config_.require_gps || state_.gps_valid);
    Conditions conditions;
    Event events[EventDetector::kMaxEvents];
    const int n = detector_.update(rc, rc_age_ms, sensors_ready, in.imu_ok, conditions, events);
    out.change_count = 0;
    for (int i = 0; i < n; ++i) {
        const FlightState before = machine_.state();
        const bool changed = machine_.dispatch(events[i], conditions);
        const bool arm_related = events[i] == Event::ArmRequest || events[i] == Event::DisarmRequest;
        if ((changed || (arm_related && machine_.last_rejected()) ) && out.change_count < kMaxStateEvents) {
            out.changes[out.change_count++] = {before, machine_.state(), events[i], changed};
        }
        if (changed) {
            Controller* c = controller_for(machine_.info().controller);
            if (c != nullptr) c->reset();
            if (before == FlightState::Disarmed && machine_.info().outputs_armed) {
                estimator_.reset_altitude_reference();  // altitude 0 = where we armed
            }
        }
    }

    // 3. Control
    const StateInfo& info = machine_.info();
    config_.sticks.throttle_ch = config_.rc.throttle_ch;  // one throttle channel for arming and flying
    out.pilot = pilot_from_rc(rc.ch, RcSample::kChannels, config_.sticks, conditions.rc_ok);
    ControlOutput command;
    if (Controller* c = controller_for(info.controller)) command = c->update(state_, out.pilot, dt);

    // 4. Mix
    mixer_.mix(command, out.pilot, info.outputs_armed, out.pulses);

    out.state = state_;
    out.status.t_ms = now_ms;
    out.status.state = static_cast<uint8_t>(machine_.state());
    out.status.armed = info.outputs_armed;
    out.status.out = command;
}

void log_state_event(const StateEvent& e, uint32_t t_ms, LogLine& line) {
    line.start(StateEvent::kStream, t_ms).s(to_string(e.from)).s(to_string(e.event)).s(to_string(e.to))
        .s(e.accepted ? "ok" : "refused");
}

}  // namespace ap
