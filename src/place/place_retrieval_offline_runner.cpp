#include "fast_livo/place/place_retrieval_offline_runner.h"

#include <filesystem>
#include <fstream>
#include <iomanip>

namespace fast_livo::place
{
namespace
{
void WriteSummaryFile(const std::filesystem::path &path, const PlaceRetrievalSummary &summary)
{
  std::ofstream out(path, std::ios::out | std::ios::trunc);
  out << "committed_keyframes_total=" << summary.committed_keyframes_total << '\n';
  out << "query_count=" << summary.query_count << '\n';
  out << "accepted_query_count=" << summary.accepted_query_count << '\n';
  out << std::fixed << std::setprecision(6);
  out << "average_accepted_per_query=" << summary.average_accepted_per_query << '\n';
  out << "top1_non_empty_ratio=" << summary.top1_non_empty_ratio << '\n';
  out << "topk_non_empty_ratio=" << summary.topk_non_empty_ratio << '\n';
  for (const auto &entry : summary.rejection_counts)
  {
    out << "rejection_" << ToString(entry.first) << '=' << entry.second << '\n';
  }
}

void WriteCandidateRows(std::ofstream &out,
                        const PlaceQueryResult &query_result,
                        const bool accepted)
{
  const auto &rows = accepted ? query_result.accepted_top_k : query_result.rejected_debug;
  for (const auto &candidate : rows)
  {
    out << query_result.query_keyframe_id << ','
        << candidate.candidate_keyframe_id << ','
        << candidate.query_submap_id << ','
        << candidate.candidate_submap_id << ','
        << candidate.candidate_epoch_id << ','
        << std::fixed << std::setprecision(6)
        << candidate.descriptor_score_raw << ','
        << candidate.score << ','
        << candidate.best_sector_shift << ','
        << candidate.yaw_hint_deg << ','
        << candidate.time_separation_sec << ','
        << candidate.travel_separation_m << ','
        << ToString(candidate.rejection_reason) << ','
        << (accepted ? "true" : "false") << '\n';
  }
}
} // namespace

PlaceRetrievalOfflineRunner::PlaceRetrievalOfflineRunner(const RetrievalConfig &config)
    : config_(config)
{
}

OfflineRetrievalResult PlaceRetrievalOfflineRunner::Run(const std::vector<PlaceEntry> &entries) const
{
  OfflineRetrievalResult result;
  PlaceRetrievalDatabase database;
  database.AddCommittedEntries(entries);
  PlaceRetrievalEngine engine(config_);

  result.summary.committed_keyframes_total = database.Size();
  result.summary.query_count = database.Size();

  std::size_t total_accepted = 0;
  for (const auto &query : database.Entries())
  {
    auto query_result = engine.Query(query, database);
    total_accepted += query_result.accepted_top_k.size();
    if (!query_result.accepted_top_k.empty())
    {
      ++result.summary.accepted_query_count;
    }
    for (const auto &entry : query_result.rejection_counts)
    {
      result.summary.rejection_counts[entry.first] += entry.second;
    }
    result.queries.push_back(std::move(query_result));
  }

  if (result.summary.query_count > 0)
  {
    result.summary.average_accepted_per_query =
        static_cast<double>(total_accepted) / static_cast<double>(result.summary.query_count);
    result.summary.top1_non_empty_ratio =
        static_cast<double>(result.summary.accepted_query_count) / static_cast<double>(result.summary.query_count);
    result.summary.topk_non_empty_ratio = result.summary.top1_non_empty_ratio;
  }
  return result;
}

void PlaceRetrievalOfflineRunner::WriteReports(const OfflineRetrievalResult &result) const
{
  if (config_.output_dir.empty())
  {
    return;
  }

  std::filesystem::create_directories(config_.output_dir);
  const auto summary_path = std::filesystem::path(config_.output_dir) / "retrieval_summary.txt";
  const auto candidate_path = std::filesystem::path(config_.output_dir) / "retrieval_candidates.csv";

  WriteSummaryFile(summary_path, result.summary);

  std::ofstream out(candidate_path, std::ios::out | std::ios::trunc);
  out << "query_keyframe_id,candidate_keyframe_id,query_submap_id,candidate_submap_id,candidate_epoch_id,"
      << "descriptor_score_raw,score,best_sector_shift,yaw_hint_deg,time_separation_sec,travel_separation_m,"
      << "rejection_reason,accepted\n";
  for (const auto &query_result : result.queries)
  {
    WriteCandidateRows(out, query_result, true);
    WriteCandidateRows(out, query_result, false);
  }
}

} // namespace fast_livo::place
