#include "fast_livo/submap/keyframe_manager.h"

#include <cmath>

namespace fast_livo::submap
{

void KeyframeManager::Configure(const ArchiveConfig &config)
{
  config_ = config;
}

KeyframeRecord &KeyframeManager::Append(const ArchiveFrameInput &input,
                                        const std::uint64_t map_epoch_id,
                                        const bool is_committed)
{
  KeyframeRecord record;
  record.id = next_keyframe_id_++;
  record.frame_num = input.frame_num;
  record.map_epoch_id = map_epoch_id;
  record.stamp = SecToRosTime(input.update_time_sec);
  record.T_w_i = input.T_w_i;
  record.T_w_l = input.T_w_l;
  record.state = input.runtime_snapshot.state;
  record.runtime_snapshot = input.runtime_snapshot;
  record.effective_feature_num = input.effective_feature_num;
  record.average_residual = input.average_residual;
  record.measurement_reliable = input.measurement_reliable;
  record.is_committed = is_committed;
  record.is_valid = true;
  record.descriptor_ready = false;
  record.pointcloud_ready = false;
  record.submap_id = kInvalidArchiveId;
  if (input.archive_cloud)
  {
    record.keyframe_cloud.reset(new PointCloudXYZI(*input.archive_cloud));
    record.pointcloud_ready = true;
  }
  records_.push_back(std::move(record));
  return records_.back();
}

KeyframeRecord *KeyframeManager::LastKeyframe()
{
  return records_.empty() ? nullptr : &records_.back();
}

const KeyframeRecord *KeyframeManager::LastKeyframe() const
{
  return records_.empty() ? nullptr : &records_.back();
}

KeyframeRecord *KeyframeManager::FindById(const std::uint64_t id)
{
  for (auto &record : records_)
  {
    if (record.id == id)
    {
      return &record;
    }
  }
  return nullptr;
}

const KeyframeRecord *KeyframeManager::FindById(const std::uint64_t id) const
{
  for (const auto &record : records_)
  {
    if (record.id == id)
    {
      return &record;
    }
  }
  return nullptr;
}

const std::vector<KeyframeRecord> &KeyframeManager::Records() const
{
  return records_;
}

std::size_t KeyframeManager::Size() const
{
  return records_.size();
}

void KeyframeManager::Clear()
{
  next_keyframe_id_ = 0;
  records_.clear();
}

rclcpp::Time KeyframeManager::SecToRosTime(const double stamp_sec)
{
  const auto nanoseconds = static_cast<std::int64_t>(std::llround(std::max(0.0, stamp_sec) * 1e9));
  return rclcpp::Time(nanoseconds, RCL_ROS_TIME);
}

} // namespace fast_livo::submap
