#ifndef FAST_LIVO_PLACE_PLACE_VERIFICATION_OFFLINE_RUNNER_H_
#define FAST_LIVO_PLACE_PLACE_VERIFICATION_OFFLINE_RUNNER_H_

#include "fast_livo/place/place_candidate_submap_builder.h"
#include "fast_livo/place/place_geometric_verifier.h"
#include "fast_livo/place/place_retrieval_engine.h"

namespace fast_livo::place
{

class PlaceVerificationOfflineRunner
{
public:
  PlaceVerificationOfflineRunner(const RetrievalConfig &retrieval_config,
                                 const VerificationConfig &verification_config);

  OfflineVerificationResult Run(const std::vector<VerificationEntry> &entries) const;
  void WriteReports(const OfflineVerificationResult &result) const;

private:
  static PlaceEntry ToPlaceEntry(const VerificationEntry &entry);
  static std::vector<PlaceCandidate> DeduplicateBySubmap(const std::vector<PlaceCandidate> &accepted);
  static bool CandidateSorter(const VerifiedPlaceCandidate &lhs, const VerifiedPlaceCandidate &rhs);
  static void AccumulateSummary(const VerificationQueryResult &query, PlaceVerificationSummary *summary);

  RetrievalConfig retrieval_config_;
  VerificationConfig verification_config_;
};

} // namespace fast_livo::place

#endif
