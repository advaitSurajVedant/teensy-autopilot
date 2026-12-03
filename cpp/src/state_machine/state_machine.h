// Table-driven flight state machine.
//
// The behaviour lives in two tables in flight_rules.cpp:
//   * kStates:      what each state means (are outputs live? which controller?)
//   * kTransitions: {from, event, guard, to} rows, checked top to bottom
// To add a transition, add a row. To add a state, add it to the enum, give it a
// row in kStates, and add rows that enter/leave it. Nothing else changes.
#pragma once

#include <cstddef>
#include <cstdint>

namespace ap {

enum class FlightState : uint8_t {
    Boot,
    Preflight,  // waiting for required sensors
    Disarmed,   // ready, outputs at their safe values
    Manual,     // armed, pilot sticks go straight to the surfaces
    Stabilize,  // armed, attitude controller holds the stick angle
    Failsafe,   // armed, lost RC: throttle cut, surfaces neutral
    Count,
    Any = 0xFF,  // wildcard for the `from` column
};

enum class Event : uint8_t {
    BootDone,
    SensorsReady,
    SensorsLost,
    ArmRequest,
    DisarmRequest,
    SelectManual,
    SelectStabilize,
    RcLost,
    RcRestored,
    Count,
};

enum class ControllerKind : uint8_t { None, Manual, Stabilize, Failsafe };

// Everything guards may look at. Filled once per control cycle.
struct Conditions {
    bool sensors_ready = false;  // all required sensors healthy
    bool attitude_ok = false;    // AHRS healthy
    bool rc_ok = false;          // RC frames arriving
    bool throttle_low = false;   // throttle stick at the bottom
};

using Guard = bool (*)(const Conditions&);

struct Transition {
    FlightState from;
    Event event;
    Guard guard;  // nullptr = always allowed
    FlightState to;
};

struct StateInfo {
    FlightState state;
    const char* name;
    bool outputs_armed;  // false: every channel gets its disarmed value
    ControllerKind controller;
};

const char* to_string(FlightState s);
const char* to_string(Event e);
const StateInfo& state_info(FlightState s);

class StateMachine {
public:
    StateMachine();  // uses the tables in flight_rules.cpp
    StateMachine(const Transition* table, size_t rows) : table_(table), rows_(rows) {}

    // Applies the first matching row. Returns true if the state changed.
    bool dispatch(Event e, const Conditions& c);

    FlightState state() const { return state_; }
    const StateInfo& info() const { return state_info(state_); }
    // Set when an event matched a row but its guard said no (for logging).
    bool last_rejected() const { return last_rejected_; }

private:
    const Transition* table_;
    size_t rows_;
    FlightState state_ = FlightState::Boot;
    bool last_rejected_ = false;
};

}  // namespace ap
