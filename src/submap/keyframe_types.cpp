#include "fast_livo/submap/keyframe_types.h"

namespace fast_livo::submap
{

const char *ToString(const KeyframeSelectionReason reason)
{
  switch (reason)
  {
  case KeyframeSelectionReason::kNone:
    return "none";
  case KeyframeSelectionReason::kBootstrap:
    return "bootstrap";
  case KeyframeSelectionReason::kTranslation:
    return "translation";
  case KeyframeSelectionReason::kRotation:
    return "rotation";
  case KeyframeSelectionReason::kTime:
    return "time";
  case KeyframeSelectionReason::kStateBoundary:
    return "state_boundary";
  default:
    return "unknown";
  }
}

const char *ToString(const SubmapClosingReason reason)
{
  switch (reason)
  {
  case SubmapClosingReason::kOpen:
    return "open";
  case SubmapClosingReason::kMaxKeyframes:
    return "max_keyframes";
  case SubmapClosingReason::kMaxTravel:
    return "max_travel";
  case SubmapClosingReason::kMaxDt:
    return "max_dt";
  case SubmapClosingReason::kStateBoundary:
    return "state_boundary";
  default:
    return "unknown";
  }
}

} // namespace fast_livo::submap
