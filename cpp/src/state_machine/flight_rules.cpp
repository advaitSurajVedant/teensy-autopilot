// THE FLIGHT LOGIC TABLES. Edit this file to change how the vehicle behaves.
#include "state_machine/flight_rules.h"

namespace ap::rules {

namespace {
// Guards: small named predicates so the table reads like a sentence.
bool can_arm(const Conditions& c) { return c.sensors_ready && c.rc_ok && c.throttle_low; }
bool throttle_low(const Conditions& c) { return c.throttle_low; }
bool attitude_ok(const Conditions& c) { return c.attitude_ok; }
}  // namespace

using S = FlightState;
using E = Event;
using C = ControllerKind;

const StateInfo kStates[] = {
    //  state          name         outputs  controller
    {S::Boot,      "boot",      false, C::None},
    {S::Preflight, "preflight", false, C::None},
    {S::Disarmed,  "disarmed",  false, C::None},
    {S::Manual,    "manual",    true,  C::Manual},
    {S::Stabilize, "stabilize", true,  C::Stabilize},
    {S::Failsafe,  "failsafe",  true,  C::Failsafe},
};
const size_t kStateCount = sizeof(kStates) / sizeof(kStates[0]);

const Transition kTransitions[] = {
    //  from          event               guard          to
    {S::Boot,      E::BootDone,        nullptr,       S::Preflight},
    {S::Preflight, E::SensorsReady,    nullptr,       S::Disarmed},
    {S::Disarmed,  E::SensorsLost,     nullptr,       S::Preflight},
    {S::Disarmed,  E::ArmRequest,      can_arm,       S::Manual},

    // Mode switch (sent every cycle while armed; ignored if already in that mode)
    {S::Manual,    E::SelectStabilize, attitude_ok,   S::Stabilize},
    {S::Stabilize, E::SelectManual,    nullptr,       S::Manual},
    {S::Stabilize, E::SensorsLost,     nullptr,       S::Manual},  // fall back to sticks

    // Disarming requires throttle low, except in failsafe (no sticks to check)
    {S::Manual,    E::DisarmRequest,   throttle_low,  S::Disarmed},
    {S::Stabilize, E::DisarmRequest,   throttle_low,  S::Disarmed},
    {S::Failsafe,  E::DisarmRequest,   nullptr,       S::Disarmed},

    // RC loss
    {S::Manual,    E::RcLost,          nullptr,       S::Failsafe},
    {S::Stabilize, E::RcLost,          nullptr,       S::Failsafe},
    {S::Failsafe,  E::RcRestored,      nullptr,       S::Manual},
};
const size_t kTransitionCount = sizeof(kTransitions) / sizeof(kTransitions[0]);

}  // namespace ap::rules
