#include "fast_livo/place/place_verification_offline_runner.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <unordered_map>
#include <unordered_set>

namespace fast_livo::place
{
namespace
{
void WriteSummaryFile(const std::filesystem::path &path, const PlaceVerificationSummary &summary)
{
  std::ofstream out(path, std::ios::out | std::ios::trunc);
  out << "committed_keyframes_total=" << summary.committed_keyframes_total << '\n';
  out << "query_count=" << summary.query_count << '\n';
  out << "verified_query_count=" << summary.verified_query_count << '\n';
  out << "verified_candidate_count=" << summary.verified_candidate_count << '\n';
  out << "relocalization_seed_query_count=" << summary.relocalization_seed_query_count << '\n';
  out << "relocalization_seed_candidate_count=" << summary.relocalization_seed_candidate_count << '\n';
  out << "rejection_descriptor_gate=" << summary.rejection_descriptor_gate << '\n';
  out << "rejection_fitness=" << summary.rejection_fitness << '\n';
  out << "rejection_rmse=" << summary.rejection_rmse << '\n';
  out << "rejection_correction_bound=" << summary.rejection_correction_bound << '\n';
  out << "rejection_missing_candidate_submap=" << summary.rejection_missing_candidate_submap << '\n';
  out << "rejection_missing_query_cloud=" << summary.rejection_missing_query_cloud << '\n';
  out << "rejection_icp_not_converged=" << summary.rejection_icp_not_converged << '\n';
}

void WriteRows(std::ofstream &out, const std::vector<VerifiedPlaceCandidate> &rows)
{
  for (const auto &candidate : rows)
  {
    out << candidate.query_keyframe_id << ','
        << candidate.candidate_keyframe_id << ','
        << candidate.query_submap_id << ','
        << candidate.candidate_submap_id << ','
        << candidate.candidate_epoch_id << ','
        << std::fixed << std::setprecision(6)
        << candidate.query_stamp_sec << ','
        << candidate.candidate_stamp_sec << ','
        << candidate.descriptor_score_raw << ','
        << candidate.score << ','
        << candidate.best_sector_shift << ','
        << candidate.yaw_hint_deg << ','
        << candidate.time_separation_sec << ','
        << candidate.travel_separation_m << ','
        << (candidate.verification_passed ? "true" : "false") << ','
        << (candidate.relocalization_seed_eligible ? "true" : "false") << ','
        << candidate.fitness << ','
        << candidate.rmse << ','
        << candidate.translation_correction_m << ','
        << candidate.yaw_correction_deg << ','
        << ToString(candidate.verification_rejection_reason) << '\n';
  }
}
} // namespace

PlaceVerificationOfflineRunner::PlaceVerificationOfflineRunner(const RetrievalConfig &retrieval_config,
                                                               const VerificationConfig &verification_config)
    : retrieval_config_(retrieval_config),
      verification_config_(verification_config)
{
}

OfflineVerificationResult PlaceVerificationOfflineRunner::Run(const std::vector<VerificationEntry> &entries) const
{
  OfflineVerificationResult result;
  PlaceRetrievalDatabase database;
  std::vector<PlaceEntry> place_entries;
  place_entries.reserve(entries.size());
  for (const auto &entry : entries)
  {
    place_entries.push_back(ToPlaceEntry(entry));
  }
  database.AddCommittedEntries(place_entries);

  std::vector<VerificationEntry> committed_entries;
  committed_entries.reserve(entries.size());
  std::unordered_map<std::uint64_t, VerificationEntry> entry_by_id;
  for (const auto &entry : entries)
  {
    if (entry.is_committed &&
        entry.descriptor_ready &&
        entry.runtime_snapshot.state == fast_livo::runtime::RuntimeState::kTracking)
    {
      committed_entries.push_back(entry);
      entry_by_id.emplace(entry.keyframe_id, entry);
    }
  }
  std::sort(committed_entries.begin(), committed_entries.end(), [](const auto &lhs, const auto &rhs) {
    return lhs.keyframe_id < rhs.keyframe_id;
  });

  PlaceRetrievalEngine retrieval_engine(retrieval_config_);
  PlaceCandidateSubmapBuilder submap_builder(verification_config_);
  PlaceGeometricVerifier verifier(verification_config_);

  result.summary.committed_keyframes_total = database.Size();
  result.summary.query_count = committed_entries.size();

  for (const auto &query_entry : committed_entries)
  {
    const auto retrieval = retrieval_engine.Query(ToPlaceEntry(query_entry), database);
    VerificationQueryResult query_result;
    query_result.query_keyframe_id = query_entry.keyframe_id;

    const auto deduped = DeduplicateBySubmap(retrieval.accepted_top_k);
    query_result.verified_candidates.reserve(deduped.size());
    query_result.rejected_debug.reserve(std::min<std::size_t>(deduped.size(), verification_config_.max_rejected_debug_per_query));

    for (const auto &candidate : deduped)
    {
      VerifiedPlaceCandidate verified;
      const auto candidate_entry_it = entry_by_id.find(candidate.candidate_keyframe_id);
      const double candidate_stamp_sec =
          candidate_entry_it != entry_by_id.end() ? candidate_entry_it->second.stamp.seconds() : 0.0;
      if (candidate.descriptor_score_raw < verification_config_.descriptor_min_score)
      {
        verified.query_keyframe_id = query_entry.keyframe_id;
        verified.candidate_keyframe_id = candidate.candidate_keyframe_id;
        verified.query_submap_id = query_entry.submap_id;
        verified.candidate_submap_id = candidate.candidate_submap_id;
        verified.candidate_epoch_id = candidate.candidate_epoch_id;
        verified.query_stamp_sec = query_entry.stamp.seconds();
        verified.candidate_stamp_sec = candidate_stamp_sec;
        verified.descriptor_score_raw = candidate.descriptor_score_raw;
        verified.score = candidate.score;
        verified.best_sector_shift = candidate.best_sector_shift;
        verified.yaw_hint_deg = candidate.yaw_hint_deg;
        verified.time_separation_sec = candidate.time_separation_sec;
        verified.travel_separation_m = candidate.travel_separation_m;
        verified.verification_rejection_reason = VerificationRejectionReason::kDescriptorGate;
      }
      else
      {
        const auto candidate_submap = submap_builder.Build(candidate.candidate_submap_id, committed_entries);
        if (!candidate_submap.has_value())
        {
          verified.query_keyframe_id = query_entry.keyframe_id;
          verified.candidate_keyframe_id = candidate.candidate_keyframe_id;
          verified.query_submap_id = query_entry.submap_id;
          verified.candidate_submap_id = candidate.candidate_submap_id;
          verified.candidate_epoch_id = candidate.candidate_epoch_id;
          verified.query_stamp_sec = query_entry.stamp.seconds();
          verified.candidate_stamp_sec = candidate_stamp_sec;
          verified.descriptor_score_raw = candidate.descriptor_score_raw;
          verified.score = candidate.score;
          verified.best_sector_shift = candidate.best_sector_shift;
          verified.yaw_hint_deg = candidate.yaw_hint_deg;
          verified.time_separation_sec = candidate.time_separation_sec;
          verified.travel_separation_m = candidate.travel_separation_m;
          verified.verification_rejection_reason = VerificationRejectionReason::kMissingCandidateSubmap;
        }
        else
        {
          verified = verifier.Verify(query_entry, candidate, *candidate_submap);
          verified.candidate_stamp_sec = candidate_stamp_sec;
        }
      }

      if (verified.verification_passed)
      {
        query_result.verified_candidates.push_back(verified);
      }
      else
      {
        query_result.rejection_counts[verified.verification_rejection_reason]++;
        if (query_result.rejected_debug.size() < verification_config_.max_rejected_debug_per_query)
        {
          query_result.rejected_debug.push_back(verified);
        }
      }
    }

    std::sort(query_result.verified_candidates.begin(), query_result.verified_candidates.end(), CandidateSorter);
    std::sort(query_result.rejected_debug.begin(), query_result.rejected_debug.end(), CandidateSorter);
    AccumulateSummary(query_result, &result.summary);
    result.queries.push_back(std::move(query_result));
  }

  return result;
}

void PlaceVerificationOfflineRunner::WriteReports(const OfflineVerificationResult &result) const
{
  if (verification_config_.output_dir.empty())
  {
    return;
  }

  std::filesystem::create_directories(verification_config_.output_dir);
  const auto summary_path = std::filesystem::path(verification_config_.output_dir) / "verification_summary.txt";
  const auto csv_path = std::filesystem::path(verification_config_.output_dir) / "verification_candidates.csv";

  WriteSummaryFile(summary_path, result.summary);

  std::ofstream out(csv_path, std::ios::out | std::ios::trunc);
  out << "query_keyframe_id,candidate_keyframe_id,query_submap_id,candidate_submap_id,candidate_epoch_id,"
      << "query_stamp_sec,candidate_stamp_sec,descriptor_score_raw,score,best_sector_shift,yaw_hint_deg,"
      << "time_separation_sec,travel_separation_m,verification_passed,relocalization_seed_eligible,"
      << "fitness,rmse,translation_correction_m,yaw_correction_deg,verification_rejection_reason\n";
  for (const auto &query_result : result.queries)
  {
    WriteRows(out, query_result.verified_candidates);
    WriteRows(out, query_result.rejected_debug);
  }
}

PlaceEntry PlaceVerificationOfflineRunner::ToPlaceEntry(const VerificationEntry &entry)
{
  PlaceEntry place;
  place.keyframe_id = entry.keyframe_id;
  place.keyframe_index = entry.keyframe_index;
  place.frame_num = entry.frame_num;
  place.submap_id = entry.submap_id;
  place.map_epoch_id = entry.map_epoch_id;
  place.stamp = entry.stamp;
  place.T_w_l = entry.T_w_l;
  place.travel_distance_m = entry.travel_distance_m;
  place.runtime_snapshot = entry.runtime_snapshot;
  place.is_committed = entry.is_committed;
  place.descriptor_ready = entry.descriptor_ready;
  place.descriptor = entry.descriptor;
  return place;
}

std::vector<PlaceCandidate> PlaceVerificationOfflineRunner::DeduplicateBySubmap(
    const std::vector<PlaceCandidate> &accepted)
{
  std::vector<PlaceCandidate> deduped;
  std::unordered_set<std::uint64_t> seen_submaps;
  for (const auto &candidate : accepted)
  {
    if (seen_submaps.insert(candidate.candidate_submap_id).second)
    {
      deduped.push_back(candidate);
    }
  }
  return deduped;
}

bool PlaceVerificationOfflineRunner::CandidateSorter(const VerifiedPlaceCandidate &lhs,
                                                     const VerifiedPlaceCandidate &rhs)
{
  if (lhs.verification_passed != rhs.verification_passed)
  {
    return lhs.verification_passed && !rhs.verification_passed;
  }
  if (lhs.score != rhs.score)
  {
    return lhs.score > rhs.score;
  }
  return lhs.candidate_keyframe_id < rhs.candidate_keyframe_id;
}

void PlaceVerificationOfflineRunner::AccumulateSummary(const VerificationQueryResult &query,
                                                       PlaceVerificationSummary *summary)
{
  if (summary == nullptr)
  {
    return;
  }

  bool has_verified = !query.verified_candidates.empty();
  bool has_seed = false;
  if (has_verified)
  {
    ++summary->verified_query_count;
  }

  for (const auto &candidate : query.verified_candidates)
  {
    ++summary->verified_candidate_count;
    if (candidate.relocalization_seed_eligible)
    {
      ++summary->relocalization_seed_candidate_count;
      has_seed = true;
    }
  }

  if (has_seed)
  {
    ++summary->relocalization_seed_query_count;
  }

  for (const auto &[reason, count] : query.rejection_counts)
  {
    switch (reason)
    {
    case VerificationRejectionReason::kDescriptorGate:
      summary->rejection_descriptor_gate += count;
      break;
    case VerificationRejectionReason::kFitness:
      summary->rejection_fitness += count;
      break;
    case VerificationRejectionReason::kRmse:
      summary->rejection_rmse += count;
      break;
    case VerificationRejectionReason::kCorrectionBound:
      summary->rejection_correction_bound += count;
      break;
    case VerificationRejectionReason::kMissingCandidateSubmap:
      summary->rejection_missing_candidate_submap += count;
      break;
    case VerificationRejectionReason::kMissingQueryCloud:
      summary->rejection_missing_query_cloud += count;
      break;
    case VerificationRejectionReason::kIcpNotConverged:
      summary->rejection_icp_not_converged += count;
      break;
    case VerificationRejectionReason::kNone:
      break;
    }
  }
}

} // namespace fast_livo::place
