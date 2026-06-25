#ifndef FAST_LIVO_PLACE_PLACE_RETRIEVAL_ENGINE_H_
#define FAST_LIVO_PLACE_PLACE_RETRIEVAL_ENGINE_H_

#include "fast_livo/place/place_retrieval_database.h"

namespace fast_livo::place
{

class PlaceRetrievalEngine
{
public:
  explicit PlaceRetrievalEngine(const RetrievalConfig &config);

  PlaceQueryResult Query(const PlaceEntry &query,
                         const PlaceRetrievalDatabase &database) const;
  std::vector<PlaceCandidate> QueryTopK(const PlaceEntry &query,
                                        const PlaceRetrievalDatabase &database) const;

private:
  struct ScoreResult
  {
    bool valid = false;
    double score = 0.0;
    int best_sector_shift = 0;
    double yaw_hint_deg = 0.0;
  };

  static bool IsEligibleQuery(const PlaceEntry &query);
  ScoreResult ComputeScore(const PlaceEntry &query, const PlaceEntry &candidate) const;
  static double ComputeYawHintDeg(int shift, int sector_num);

  RetrievalConfig config_;
};

} // namespace fast_livo::place

#endif
