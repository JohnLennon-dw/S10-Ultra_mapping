#ifndef FAST_LIVO_PLACE_PLACE_RETRIEVAL_OFFLINE_RUNNER_H_
#define FAST_LIVO_PLACE_PLACE_RETRIEVAL_OFFLINE_RUNNER_H_

#include "fast_livo/place/place_retrieval_engine.h"

namespace fast_livo::place
{

class PlaceRetrievalOfflineRunner
{
public:
  explicit PlaceRetrievalOfflineRunner(const RetrievalConfig &config);

  OfflineRetrievalResult Run(const std::vector<PlaceEntry> &entries) const;
  void WriteReports(const OfflineRetrievalResult &result) const;

private:
  RetrievalConfig config_;
};

} // namespace fast_livo::place

#endif
