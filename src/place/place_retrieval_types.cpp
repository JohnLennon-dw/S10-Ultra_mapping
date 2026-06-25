#include "fast_livo/place/place_retrieval_types.h"

namespace fast_livo::place
{

const char *ToString(const PlaceRejectionReason reason)
{
  switch (reason)
  {
  case PlaceRejectionReason::kNone:
    return "NONE";
  case PlaceRejectionReason::kSelf:
    return "SELF";
  case PlaceRejectionReason::kTemporalGate:
    return "TEMPORAL_GATE";
  case PlaceRejectionReason::kTravelGate:
    return "TRAVEL_GATE";
  case PlaceRejectionReason::kDescriptorNotReady:
    return "DESCRIPTOR_NOT_READY";
  case PlaceRejectionReason::kNotCommitted:
    return "NOT_COMMITTED";
  case PlaceRejectionReason::kNonTracking:
    return "NON_TRACKING";
  case PlaceRejectionReason::kDescriptorDimensionMismatch:
    return "DESCRIPTOR_DIMENSION_MISMATCH";
  default:
    return "UNKNOWN";
  }
}

} // namespace fast_livo::place
