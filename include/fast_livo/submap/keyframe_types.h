#ifndef FAST_LIVO_SUBMAP_KEYFRAME_TYPES_H_
#define FAST_LIVO_SUBMAP_KEYFRAME_TYPES_H_

#include "fast_livo/runtime/runtime_state.h"
#include "utils/types.h"

#include <Eigen/Dense>
#include <cstdint>
#include <limits>
#include <memory>
#include <rclcpp/time.hpp>
#include <vector>

namespace fast_livo::submap
{

constexpr std::uint64_t kInvalidArchiveId = std::numeric_limits<std::uint64_t>::max();

enum class KeyframeSelectionReason : std::uint8_t
{
  kNone = 0,
  kBootstrap,
  kTranslation,
  kRotation,
  kTime,
  kStateBoundary,
};

enum class SubmapClosingReason : std::uint8_t
{
  kOpen = 0,
  kMaxKeyframes,
  kMaxTravel,
  kMaxDt,
  kStateBoundary,
};

const char *ToString(KeyframeSelectionReason reason);
const char *ToString(SubmapClosingReason reason);

struct KeyframeSelectorConfig
{
  double min_translation_m = 0.15;
  double min_rotation_deg = 8.0;
  double max_dt_sec = 1.0;
  int commit_min_features = 200;
  double commit_max_residual = 0.08;
};

struct SubmapAssemblyConfig
{
  std::size_t max_keyframes = 20;
  double max_travel_m = 3.0;
  double max_dt_sec = 20.0;
};

struct DescriptorConfig
{
  bool enable_scan_context = false;
  double downsample_voxel_m = 0.10;
  int ring_num = 20;
  int sector_num = 60;
  double max_radius_m = 30.0;
};

struct ArchiveConfig
{
  bool enable = false;
  KeyframeSelectorConfig keyframe;
  SubmapAssemblyConfig submap;
  DescriptorConfig descriptor;
};

struct ArchiveFrameInput
{
  double update_time_sec = 0.0;
  std::uint64_t frame_num = 0;
  Eigen::Matrix4d T_w_i = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_w_l = Eigen::Matrix4d::Identity();
  fast_livo::runtime::RuntimeStateSnapshot runtime_snapshot;
  int effective_feature_num = 0;
  double average_residual = 0.0;
  bool measurement_reliable = true;
  // Phase 1A stores the downsampled LiDAR cloud in the LiDAR/body frame used by
  // `feats_down_body`. It is not world-aligned. Consumers must use `T_w_l` to
  // interpret or reproject this cloud in the global frame.
  PointCloudXYZI::ConstPtr archive_cloud;
};

using ScanContextDescriptorType = Eigen::MatrixXf;

struct KeyframeRecord
{
  std::uint64_t id = kInvalidArchiveId;
  std::uint64_t frame_num = 0;
  std::uint64_t map_epoch_id = 0;
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  Eigen::Matrix4d T_w_i = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d T_w_l = Eigen::Matrix4d::Identity();
  fast_livo::runtime::RuntimeState state = fast_livo::runtime::RuntimeState::kInit;
  fast_livo::runtime::RuntimeStateSnapshot runtime_snapshot;
  int effective_feature_num = 0;
  double average_residual = 0.0;
  bool measurement_reliable = true;
  bool is_committed = false;
  bool is_valid = true;
  bool descriptor_ready = false;
  bool pointcloud_ready = false;
  PointCloudXYZI::Ptr keyframe_cloud;
  ScanContextDescriptorType descriptor;
  std::uint64_t submap_id = kInvalidArchiveId;
};

struct SubmapRecord
{
  std::uint64_t id = kInvalidArchiveId;
  std::uint64_t map_epoch_id = 0;
  std::vector<std::uint64_t> keyframe_ids;
  rclcpp::Time start_stamp{0, 0, RCL_ROS_TIME};
  rclcpp::Time end_stamp{0, 0, RCL_ROS_TIME};
  double accumulated_travel_m = 0.0;
  double accumulated_dt_sec = 0.0;
  fast_livo::runtime::RuntimeState opening_runtime_state = fast_livo::runtime::RuntimeState::kInit;
  fast_livo::runtime::RuntimeState closing_runtime_state = fast_livo::runtime::RuntimeState::kInit;
  SubmapClosingReason closing_reason = SubmapClosingReason::kOpen;
  bool is_committed = false;
  bool is_valid = true;
};

struct KeyframeSelectionDecision
{
  bool create_keyframe = false;
  bool commit_eligible = false;
  KeyframeSelectionReason reason = KeyframeSelectionReason::kNone;
  double delta_translation_m = 0.0;
  double delta_rotation_deg = 0.0;
  double delta_t_sec = 0.0;
};

struct SubmapUpdateResult
{
  bool finalized_submap = false;
  bool opened_new_submap = false;
  SubmapClosingReason closing_reason = SubmapClosingReason::kOpen;
  std::uint64_t active_submap_id = kInvalidArchiveId;
};

struct ArchiveStatusSummary
{
  std::size_t total_keyframes = 0;
  std::size_t total_submaps = 0;
  std::uint64_t current_epoch_id = 0;
  std::size_t committed_keyframes = 0;
  std::size_t provisional_keyframes = 0;
  std::size_t committed_submaps = 0;
  std::size_t provisional_submaps = 0;
  std::size_t descriptor_ready_keyframes = 0;
  std::size_t descriptor_failed_keyframes = 0;
  bool last_frame_created_keyframe = false;
  bool last_frame_state_boundary = false;
  bool last_frame_opened_new_submap = false;
  bool last_frame_descriptor_ready = false;
  KeyframeSelectionReason last_keyframe_reason = KeyframeSelectionReason::kNone;
  SubmapClosingReason last_submap_closing_reason = SubmapClosingReason::kOpen;
};

} // namespace fast_livo::submap

#endif
