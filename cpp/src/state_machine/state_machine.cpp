#include "state_machine/state_machine.h"

#include "state_machine/flight_rules.h"

namespace ap {

const char* to_string(FlightState s) { return state_info(s).name; }

const char* to_string(Event e) {
    switch (e) {
        case Event::BootDone: return "boot_done";
        case Event::SensorsReady: return "sensors_ready";
        case Event::SensorsLost: return "sensors_lost";
        case Event::ArmRequest: return "arm";
        case Event::DisarmRequest: return "disarm";
        case Event::SelectManual: return "select_manual";
        case Event::SelectStabilize: return "select_stabilize";
        case Event::RcLost: return "rc_lost";
        case Event::RcRestored: return "rc_restored";
        case Event::Count: break;
    }
    return "?";
}

const StateInfo& state_info(FlightState s) {
    for (size_t i = 0; i < rules::kStateCount; ++i) {
        if (rules::kStates[i].state == s) return rules::kStates[i];
    }
    return rules::kStates[0];
}

StateMachine::StateMachine() : table_(rules::kTransitions), rows_(rules::kTransitionCount) {}

bool StateMachine::dispatch(Event e, const Conditions& c) {
    last_rejected_ = false;
    for (size_t i = 0; i < rows_; ++i) {
        const Transition& t = table_[i];
        if (t.event != e) continue;
        if (t.from != FlightState::Any && t.from != state_) continue;
        if (t.to == state_) continue;  // already there
        if (t.guard != nullptr && !t.guard(c)) {
            last_rejected_ = true;
            continue;  // a later row may still match
        }
        state_ = t.to;
        last_rejected_ = false;
        return true;
    }
    return false;
}

}  // namespace ap
