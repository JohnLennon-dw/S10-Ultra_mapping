#include "fast_livo/runtime/runtime_state.h"

namespace fast_livo::runtime
{

const char *ToString(const RuntimeState state)
{
  switch (state)
  {
  case RuntimeState::kInit:
    return "INIT";
  case RuntimeState::kAligning:
    return "ALIGNING";
  case RuntimeState::kTracking:
    return "TRACKING";
  case RuntimeState::kRecovering:
    return "RECOVERING";
  case RuntimeState::kDegraded:
    return "DEGRADED";
  case RuntimeState::kFrozen:
    return "FROZEN";
  case RuntimeState::kLost:
    return "LOST";
  default:
    return "UNKNOWN";
  }
}

} // namespace fast_livo::runtime
