#ifndef FAST_LIVO_PLACE_PLACE_RETRIEVAL_TYPES_H_
#define FAST_LIVO_PLACE_PLACE_RETRIEVAL_TYPES_H_

#include "fast_livo/runtime/runtime_state.h"
#include "fast_livo/submap/keyframe_types.h"

#include <Eigen/Dense>
#include <cstdint>
#include <map>
#include <rclcpp/time.hpp>
#include <string>
#include <vector>

namespace fast_livo::place
{

enum class PlaceRejectionReason : std::uint8_t
{
  kNone = 0,
  kSelf,
  kTemporalGate,
  kTravelGate,
  kDescriptorNotReady,
  kNotCommitted,
  kNonTracking,
  kDescriptorDimensionMismatch,
};

const char *ToString(PlaceRejectionReason reason);

struct RetrievalConfig
{
  bool enable = false;
  std::size_t top_k = 5;
  std::int64_t min_separation_keyframes = 20;
  double min_separation_sec = 10.0;
  double min_travel_distance_m = 5.0;
  bool committed_only = true;
  std::size_t max_rejected_debug_per_query = 10;
  std::string output_dir;
};

struct PlaceEntry
{
  std::uint64_t keyframe_id = 0;
  std::uint64_t keyframe_index = 0;
  std::uint64_t frame_num = 0;
  std::uint64_t submap_id = 0;
  std::uint64_t map_epoch_id = 0;
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  Eigen::Matrix4d T_w_l = Eigen::Matrix4d::Identity();
  // Accumulated path length along the committed retrieval snapshot ordering.
  double travel_distance_m = 0.0;
  fast_livo::runtime::RuntimeStateSnapshot runtime_snapshot;
  bool is_committed = false;
  bool descriptor_ready = false;
  fast_livo::submap::ScanContextDescriptorType descriptor;
};

struct PlaceCandidate
{
  std::uint64_t query_keyframe_id = 0;
  std::uint64_t candidate_keyframe_id = 0;
  std::uint64_t query_submap_id = 0;
  std::uint64_t candidate_submap_id = 0;
  std::uint64_t candidate_epoch_id = 0;
  double descriptor_score_raw = 0.0;
  double score = 0.0;
  // best_sector_shift is the positive cyclic column offset applied when
  // comparing query[:, c] against candidate[:, (c + shift) % sector_num].
  // yaw_hint_deg uses the same sign convention and represents the candidate to
  // query yaw alignment hint under this shift convention.
  int best_sector_shift = 0;
  double yaw_hint_deg = 0.0;
  double time_separation_sec = 0.0;
  double travel_separation_m = 0.0;
  bool passes_temporal_gate = false;
  bool passes_travel_gate = false;
  bool passes_state_gate = false;
  PlaceRejectionReason rejection_reason = PlaceRejectionReason::kNone;
};

struct PlaceQueryResult
{
  std::uint64_t query_keyframe_id = 0;
  std::vector<PlaceCandidate> accepted_top_k;
  std::vector<PlaceCandidate> rejected_debug;
  std::map<PlaceRejectionReason, std::size_t> rejection_counts;
};

struct PlaceRetrievalSummary
{
  std::size_t committed_keyframes_total = 0;
  std::size_t query_count = 0;
  std::size_t accepted_query_count = 0;
  double average_accepted_per_query = 0.0;
  double top1_non_empty_ratio = 0.0;
  double topk_non_empty_ratio = 0.0;
  std::map<PlaceRejectionReason, std::size_t> rejection_counts;
};

struct OfflineRetrievalResult
{
  PlaceRetrievalSummary summary;
  std::vector<PlaceQueryResult> queries;
};

} // namespace fast_livo::place

#endif
