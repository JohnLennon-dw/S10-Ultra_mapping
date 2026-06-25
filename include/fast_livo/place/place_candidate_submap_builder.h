#ifndef FAST_LIVO_PLACE_PLACE_CANDIDATE_SUBMAP_BUILDER_H_
#define FAST_LIVO_PLACE_PLACE_CANDIDATE_SUBMAP_BUILDER_H_

#include "fast_livo/place/place_verification_types.h"

#include <optional>

namespace fast_livo::place
{

class PlaceCandidateSubmapBuilder
{
public:
  explicit PlaceCandidateSubmapBuilder(const VerificationConfig &config);

  std::optional<CandidateVerificationSubmap> Build(std::uint64_t submap_id,
                                                   const std::vector<VerificationEntry> &entries) const;

private:
  VerificationConfig config_;
};

} // namespace fast_livo::place

#endif
