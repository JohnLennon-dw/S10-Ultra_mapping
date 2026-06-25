#include "fast_livo/submap/submap_manager.h"

#include <algorithm>

namespace fast_livo::submap
{

void SubmapManager::Configure(const SubmapAssemblyConfig &config)
{
  config_ = config;
}

SubmapUpdateResult SubmapManager::OnAcceptedKeyframe(const KeyframeRecord &keyframe,
                                                     const bool state_boundary,
                                                     const fast_livo::runtime::RuntimeState boundary_previous_state)
{
  SubmapUpdateResult result;

  if (records_.empty() || records_.back().closing_reason != SubmapClosingReason::kOpen)
  {
    OpenNewSubmap(keyframe);
    result.opened_new_submap = true;
    result.active_submap_id = records_.back().id;
    return result;
  }

  if (state_boundary)
  {
    FinalizeCurrent(SubmapClosingReason::kStateBoundary, boundary_previous_state);
    result.finalized_submap = true;
    result.closing_reason = SubmapClosingReason::kStateBoundary;
    OpenNewSubmap(keyframe);
    result.opened_new_submap = true;
    result.active_submap_id = records_.back().id;
    return result;
  }

  const ThresholdDecision threshold = EvaluateThresholds(keyframe);
  if (threshold.should_close)
  {
    FinalizeCurrent(threshold.reason, records_.back().closing_runtime_state);
    result.finalized_submap = true;
    result.closing_reason = threshold.reason;
    OpenNewSubmap(keyframe);
    result.opened_new_submap = true;
    result.active_submap_id = records_.back().id;
    return result;
  }

  AppendToCurrent(keyframe);
  result.active_submap_id = records_.back().id;
  return result;
}

void SubmapManager::FinalizeCurrent(const SubmapClosingReason reason,
                                    const fast_livo::runtime::RuntimeState closing_state)
{
  if (records_.empty() || records_.back().closing_reason != SubmapClosingReason::kOpen)
  {
    return;
  }

  auto &current = records_.back();
  current.closing_reason = reason;
  current.closing_runtime_state = closing_state;
  has_current_last_pose_ = false;
}

const std::vector<SubmapRecord> &SubmapManager::Records() const
{
  return records_;
}

const SubmapRecord *SubmapManager::Current() const
{
  if (records_.empty() || records_.back().closing_reason != SubmapClosingReason::kOpen)
  {
    return nullptr;
  }
  return &records_.back();
}

std::size_t SubmapManager::Size() const
{
  return records_.size();
}

void SubmapManager::Clear()
{
  next_submap_id_ = 0;
  records_.clear();
  has_current_last_pose_ = false;
}

void SubmapManager::OpenNewSubmap(const KeyframeRecord &keyframe)
{
  SubmapRecord record;
  record.id = next_submap_id_++;
  record.map_epoch_id = keyframe.map_epoch_id;
  record.keyframe_ids.push_back(keyframe.id);
  record.start_stamp = keyframe.stamp;
  record.end_stamp = keyframe.stamp;
  record.accumulated_travel_m = 0.0;
  record.accumulated_dt_sec = 0.0;
  record.opening_runtime_state = keyframe.state;
  record.closing_runtime_state = keyframe.state;
  record.closing_reason = SubmapClosingReason::kOpen;
  record.is_committed = keyframe.is_committed;
  record.is_valid = true;
  records_.push_back(std::move(record));
  current_last_pose_ = keyframe.T_w_l;
  has_current_last_pose_ = true;
}

void SubmapManager::AppendToCurrent(const KeyframeRecord &keyframe)
{
  auto &current = records_.back();
  current.keyframe_ids.push_back(keyframe.id);
  current.accumulated_travel_m += PoseDistanceMeters(current_last_pose_, keyframe.T_w_l);
  current.end_stamp = keyframe.stamp;
  current.accumulated_dt_sec = StampDeltaSeconds(current.start_stamp, current.end_stamp);
  current.closing_runtime_state = keyframe.state;
  current.is_committed = current.is_committed && keyframe.is_committed;
  current_last_pose_ = keyframe.T_w_l;
  has_current_last_pose_ = true;
}

SubmapManager::ThresholdDecision SubmapManager::EvaluateThresholds(const KeyframeRecord &candidate) const
{
  ThresholdDecision decision;
  if (records_.empty() || records_.back().closing_reason != SubmapClosingReason::kOpen)
  {
    return decision;
  }

  const auto &current = records_.back();
  if (config_.max_keyframes > 0 && current.keyframe_ids.size() >= config_.max_keyframes)
  {
    decision.should_close = true;
    decision.reason = SubmapClosingReason::kMaxKeyframes;
    return decision;
  }

  const double prospective_travel =
      current.accumulated_travel_m + PoseDistanceMeters(current_last_pose_, candidate.T_w_l);
  if (config_.max_travel_m > 0.0 && prospective_travel > config_.max_travel_m)
  {
    decision.should_close = true;
    decision.reason = SubmapClosingReason::kMaxTravel;
    return decision;
  }

  const double prospective_dt = StampDeltaSeconds(current.start_stamp, candidate.stamp);
  if (config_.max_dt_sec > 0.0 && prospective_dt > config_.max_dt_sec)
  {
    decision.should_close = true;
    decision.reason = SubmapClosingReason::kMaxDt;
    return decision;
  }

  return decision;
}

double SubmapManager::PoseDistanceMeters(const Eigen::Matrix4d &lhs, const Eigen::Matrix4d &rhs)
{
  return (lhs.block<3, 1>(0, 3) - rhs.block<3, 1>(0, 3)).norm();
}

double SubmapManager::StampDeltaSeconds(const rclcpp::Time &lhs, const rclcpp::Time &rhs)
{
  return std::max(0.0, (rhs - lhs).seconds());
}

} // namespace fast_livo::submap
