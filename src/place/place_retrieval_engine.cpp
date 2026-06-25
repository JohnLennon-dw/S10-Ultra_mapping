#include "fast_livo/place/place_retrieval_engine.h"

#include <algorithm>
#include <cmath>

namespace fast_livo::place
{
namespace
{
constexpr double kDescriptorEps = 1e-9;

bool CandidateSorter(const PlaceCandidate &lhs, const PlaceCandidate &rhs)
{
  if (lhs.score != rhs.score)
  {
    return lhs.score > rhs.score;
  }
  return lhs.candidate_keyframe_id < rhs.candidate_keyframe_id;
}
} // namespace

PlaceRetrievalEngine::PlaceRetrievalEngine(const RetrievalConfig &config)
    : config_(config)
{
}

PlaceQueryResult PlaceRetrievalEngine::Query(const PlaceEntry &query,
                                             const PlaceRetrievalDatabase &database) const
{
  PlaceQueryResult result;
  result.query_keyframe_id = query.keyframe_id;

  if (!IsEligibleQuery(query) || database.Size() == 0)
  {
    return result;
  }

  std::vector<PlaceCandidate> accepted;
  std::vector<PlaceCandidate> rejected;
  accepted.reserve(database.Size());
  rejected.reserve(database.Size());

  for (const auto &candidate_entry : database.Entries())
  {
    PlaceCandidate candidate;
    candidate.query_keyframe_id = query.keyframe_id;
    candidate.candidate_keyframe_id = candidate_entry.keyframe_id;
    candidate.query_submap_id = query.submap_id;
    candidate.candidate_submap_id = candidate_entry.submap_id;
    candidate.candidate_epoch_id = candidate_entry.map_epoch_id;
    candidate.time_separation_sec = std::abs((query.stamp - candidate_entry.stamp).seconds());
    candidate.travel_separation_m = std::abs(query.travel_distance_m - candidate_entry.travel_distance_m);
    candidate.passes_state_gate =
        query.runtime_snapshot.state == fast_livo::runtime::RuntimeState::kTracking &&
        candidate_entry.runtime_snapshot.state == fast_livo::runtime::RuntimeState::kTracking &&
        query.is_committed && candidate_entry.is_committed &&
        query.descriptor_ready && candidate_entry.descriptor_ready;

    if (candidate.candidate_keyframe_id == candidate.query_keyframe_id)
    {
      candidate.rejection_reason = PlaceRejectionReason::kSelf;
      result.rejection_counts[candidate.rejection_reason]++;
      rejected.push_back(candidate);
      continue;
    }

    const auto score = ComputeScore(query, candidate_entry);
    if (!score.valid)
    {
      candidate.rejection_reason = PlaceRejectionReason::kDescriptorDimensionMismatch;
      result.rejection_counts[candidate.rejection_reason]++;
      rejected.push_back(candidate);
      continue;
    }

    candidate.descriptor_score_raw = score.score;
    candidate.score = score.score;
    candidate.best_sector_shift = score.best_sector_shift;
    candidate.yaw_hint_deg = score.yaw_hint_deg;

    if (!candidate.passes_state_gate)
    {
      candidate.rejection_reason = !query.is_committed || !candidate_entry.is_committed
                                       ? PlaceRejectionReason::kNotCommitted
                                       : (!query.descriptor_ready || !candidate_entry.descriptor_ready
                                              ? PlaceRejectionReason::kDescriptorNotReady
                                              : PlaceRejectionReason::kNonTracking);
      result.rejection_counts[candidate.rejection_reason]++;
      rejected.push_back(candidate);
      continue;
    }

    const auto keyframe_separation =
        static_cast<std::int64_t>(std::llabs(static_cast<long long>(query.keyframe_index) -
                                             static_cast<long long>(candidate_entry.keyframe_index)));
    candidate.passes_temporal_gate =
        keyframe_separation >= config_.min_separation_keyframes &&
        candidate.time_separation_sec >= config_.min_separation_sec;
    if (!candidate.passes_temporal_gate)
    {
      candidate.rejection_reason = PlaceRejectionReason::kTemporalGate;
      result.rejection_counts[candidate.rejection_reason]++;
      rejected.push_back(candidate);
      continue;
    }

    candidate.passes_travel_gate =
        candidate.travel_separation_m >= config_.min_travel_distance_m;
    if (!candidate.passes_travel_gate)
    {
      candidate.rejection_reason = PlaceRejectionReason::kTravelGate;
      result.rejection_counts[candidate.rejection_reason]++;
      rejected.push_back(candidate);
      continue;
    }

    accepted.push_back(candidate);
  }

  std::sort(accepted.begin(), accepted.end(), CandidateSorter);
  if (accepted.size() > config_.top_k)
  {
    accepted.resize(config_.top_k);
  }

  std::sort(rejected.begin(), rejected.end(), CandidateSorter);
  if (rejected.size() > config_.max_rejected_debug_per_query)
  {
    rejected.resize(config_.max_rejected_debug_per_query);
  }

  result.accepted_top_k = std::move(accepted);
  result.rejected_debug = std::move(rejected);
  return result;
}

std::vector<PlaceCandidate> PlaceRetrievalEngine::QueryTopK(const PlaceEntry &query,
                                                            const PlaceRetrievalDatabase &database) const
{
  return Query(query, database).accepted_top_k;
}

bool PlaceRetrievalEngine::IsEligibleQuery(const PlaceEntry &query)
{
  return query.is_committed &&
         query.descriptor_ready &&
         query.runtime_snapshot.state == fast_livo::runtime::RuntimeState::kTracking &&
         query.descriptor.rows() > 0 &&
         query.descriptor.cols() > 0;
}

PlaceRetrievalEngine::ScoreResult PlaceRetrievalEngine::ComputeScore(const PlaceEntry &query,
                                                                     const PlaceEntry &candidate) const
{
  ScoreResult result;
  if (query.descriptor.rows() != candidate.descriptor.rows() ||
      query.descriptor.cols() != candidate.descriptor.cols() ||
      query.descriptor.rows() == 0 ||
      query.descriptor.cols() == 0)
  {
    return result;
  }

  const int sector_num = query.descriptor.cols();
  double best_score = -1.0;
  int best_shift = 0;
  for (int shift = 0; shift < sector_num; ++shift)
  {
    double total = 0.0;
    int valid_columns = 0;
    for (int col = 0; col < sector_num; ++col)
    {
      const auto query_column = query.descriptor.col(col);
      const auto candidate_column = candidate.descriptor.col((col + shift) % sector_num);
      const double query_norm = query_column.norm();
      const double candidate_norm = candidate_column.norm();
      if (query_norm <= kDescriptorEps || candidate_norm <= kDescriptorEps)
      {
        continue;
      }

      total += query_column.dot(candidate_column) / (query_norm * candidate_norm);
      ++valid_columns;
    }

    const double shift_score = valid_columns > 0 ? total / static_cast<double>(valid_columns) : 0.0;
    if (shift_score > best_score || (shift_score == best_score && shift < best_shift))
    {
      best_score = shift_score;
      best_shift = shift;
    }
  }

  result.valid = true;
  result.score = std::max(0.0, best_score);
  result.best_sector_shift = best_shift;
  result.yaw_hint_deg = ComputeYawHintDeg(best_shift, sector_num);
  return result;
}

double PlaceRetrievalEngine::ComputeYawHintDeg(const int shift, const int sector_num)
{
  if (sector_num <= 0)
  {
    return 0.0;
  }
  return static_cast<double>(shift) * (360.0 / static_cast<double>(sector_num));
}

} // namespace fast_livo::place
