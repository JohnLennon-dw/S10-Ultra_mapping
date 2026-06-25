#ifndef FAST_LIVO_PLACE_PLACE_GEOMETRIC_VERIFIER_H_
#define FAST_LIVO_PLACE_PLACE_GEOMETRIC_VERIFIER_H_

#include "fast_livo/place/place_verification_types.h"

namespace fast_livo::place
{

class PlaceGeometricVerifier
{
public:
  explicit PlaceGeometricVerifier(const VerificationConfig &config);

  VerifiedPlaceCandidate Verify(const VerificationEntry &query,
                                const PlaceCandidate &candidate,
                                const CandidateVerificationSubmap &candidate_submap) const;

private:
  static double ComputeYawDegrees(const Eigen::Matrix4d &transform);

  VerificationConfig config_;
};

} // namespace fast_livo::place

#endif
