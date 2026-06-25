#ifndef FAST_LIVO_PLACE_PLACE_VERIFICATION_TYPES_H_
#define FAST_LIVO_PLACE_PLACE_VERIFICATION_TYPES_H_

#include "fast_livo/place/place_retrieval_types.h"
#include "utils/types.h"

#include <Eigen/Dense>
#include <cstdint>
#include <map>
#include <rclcpp/time.hpp>
#include <string>
#include <vector>

namespace fast_livo::place
{

enum class VerificationRejectionReason : std::uint8_t
{
  kNone = 0,
  kDescriptorGate,
  kMissingQueryCloud,
  kMissingCandidateSubmap,
  kIcpNotConverged,
  kFitness,
  kRmse,
  kCorrectionBound,
};

const char *ToString(VerificationRejectionReason reason);

struct VerificationConfig
{
  bool enable = false;
  std::string output_dir;
  std::size_t max_rejected_debug_per_query = 10;
  double descriptor_min_score = 0.80;
  double candidate_submap_voxel_m = 0.15;
  double icp_max_correspondence_distance = 1.0;
  int icp_max_iterations = 50;
  double icp_transformation_epsilon = 1e-4;
  double icp_euclidean_fitness_epsilon = 1e-3;
  bool use_yaw_hint_initialization = true;
  double verification_max_fitness = 0.50;
  double verification_max_rmse = 0.75;
  double verification_max_translation_correction_m = 5.0;
  double verification_max_yaw_correction_deg = 90.0;
  double relocalization_seed_min_descriptor_score = 0.90;
  double relocalization_seed_max_fitness = 0.25;
  double relocalization_seed_max_rmse = 0.50;
  double relocalization_seed_max_translation_correction_m = 2.5;
  double relocalization_seed_max_yaw_correction_deg = 35.0;
};

struct VerificationEntry
{
  std::uint64_t keyframe_id = 0;
  std::uint64_t keyframe_index = 0;
  std::uint64_t frame_num = 0;
  std::uint64_t submap_id = 0;
  std::uint64_t map_epoch_id = 0;
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  Eigen::Matrix4d T_w_l = Eigen::Matrix4d::Identity();
  double travel_distance_m = 0.0;
  fast_livo::runtime::RuntimeStateSnapshot runtime_snapshot;
  bool is_committed = false;
  bool descriptor_ready = false;
  fast_livo::submap::ScanContextDescriptorType descriptor;
  PointCloudXYZI::ConstPtr keyframe_cloud;
};

struct CandidateVerificationSubmap
{
  std::uint64_t submap_id = 0;
  std::uint64_t anchor_keyframe_id = 0;
  std::uint64_t map_epoch_id = 0;
  Eigen::Matrix4d T_w_anchor = Eigen::Matrix4d::Identity();
  std::vector<std::uint64_t> keyframe_ids;
  PointCloudXYZI::Ptr cloud;
};

struct VerifiedPlaceCandidate
{
  std::uint64_t query_keyframe_id = 0;
  std::uint64_t candidate_keyframe_id = 0;
  std::uint64_t query_submap_id = 0;
  std::uint64_t candidate_submap_id = 0;
  std::uint64_t candidate_epoch_id = 0;
  std::uint64_t anchor_keyframe_id = 0;
  double query_stamp_sec = 0.0;
  double candidate_stamp_sec = 0.0;
  double descriptor_score_raw = 0.0;
  double score = 0.0;
  int best_sector_shift = 0;
  double yaw_hint_deg = 0.0;
  double time_separation_sec = 0.0;
  double travel_separation_m = 0.0;
  bool verification_passed = false;
  bool relocalization_seed_eligible = false;
  double fitness = 0.0;
  double rmse = 0.0;
  double translation_correction_m = 0.0;
  double yaw_correction_deg = 0.0;
  VerificationRejectionReason verification_rejection_reason = VerificationRejectionReason::kNone;
};

struct VerificationQueryResult
{
  std::uint64_t query_keyframe_id = 0;
  std::vector<VerifiedPlaceCandidate> verified_candidates;
  std::vector<VerifiedPlaceCandidate> rejected_debug;
  std::map<VerificationRejectionReason, std::size_t> rejection_counts;
};

struct PlaceVerificationSummary
{
  std::size_t committed_keyframes_total = 0;
  std::size_t query_count = 0;
  std::size_t verified_query_count = 0;
  std::size_t verified_candidate_count = 0;
  std::size_t relocalization_seed_query_count = 0;
  std::size_t relocalization_seed_candidate_count = 0;
  std::size_t rejection_descriptor_gate = 0;
  std::size_t rejection_fitness = 0;
  std::size_t rejection_rmse = 0;
  std::size_t rejection_correction_bound = 0;
  std::size_t rejection_missing_candidate_submap = 0;
  std::size_t rejection_missing_query_cloud = 0;
  std::size_t rejection_icp_not_converged = 0;
};

struct OfflineVerificationResult
{
  PlaceVerificationSummary summary;
  std::vector<VerificationQueryResult> queries;
};

} // namespace fast_livo::place

#endif
