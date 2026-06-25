#include "fast_livo/place/place_verification_types.h"

namespace fast_livo::place
{

const char *ToString(VerificationRejectionReason reason)
{
  switch (reason)
  {
  case VerificationRejectionReason::kNone:
    return "NONE";
  case VerificationRejectionReason::kDescriptorGate:
    return "DESCRIPTOR_GATE";
  case VerificationRejectionReason::kMissingQueryCloud:
    return "MISSING_QUERY_CLOUD";
  case VerificationRejectionReason::kMissingCandidateSubmap:
    return "MISSING_CANDIDATE_SUBMAP";
  case VerificationRejectionReason::kIcpNotConverged:
    return "ICP_NOT_CONVERGED";
  case VerificationRejectionReason::kFitness:
    return "FITNESS";
  case VerificationRejectionReason::kRmse:
    return "RMSE";
  case VerificationRejectionReason::kCorrectionBound:
    return "CORRECTION_BOUND";
  }
  return "UNKNOWN";
}

} // namespace fast_livo::place
