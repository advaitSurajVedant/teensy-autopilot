#pragma once

#include "state_machine/state_machine.h"

namespace ap::rules {
extern const StateInfo kStates[];
extern const size_t kStateCount;
extern const Transition kTransitions[];
extern const size_t kTransitionCount;
}  // namespace ap::rules
