#include "fast_livo/submap/archive_supervisor.h"

#include <algorithm>

namespace fast_livo::submap
{

void ArchiveSupervisor::Configure(const ArchiveConfig &config)
{
  config_ = config;
  keyframe_selector_.Configure(config_.keyframe);
  descriptor_builder_.Configure(config_.descriptor);
  keyframe_manager_.Configure(config_);
  submap_manager_.Configure(config_.submap);
  status_ = ArchiveStatusSummary{};
  current_epoch_id_ = 0;
  has_last_runtime_state_ = false;
  last_runtime_state_ = fast_livo::runtime::RuntimeState::kInit;
  keyframe_manager_.Clear();
  submap_manager_.Clear();
}

void ArchiveSupervisor::OnLioFrame(const ArchiveFrameInput &input)
{
  if (!config_.enable)
  {
    status_ = ArchiveStatusSummary{};
    return;
  }

  const bool state_boundary =
      has_last_runtime_state_ &&
      IsHealthyState(last_runtime_state_) != IsHealthyState(input.runtime_snapshot.state);
  const auto previous_state = last_runtime_state_;
  status_.last_frame_created_keyframe = false;
  status_.last_frame_state_boundary = state_boundary;
  status_.last_frame_opened_new_submap = false;
  status_.last_frame_descriptor_ready = false;
  status_.last_keyframe_reason = KeyframeSelectionReason::kNone;
  status_.last_submap_closing_reason = SubmapClosingReason::kOpen;

  if (state_boundary)
  {
    ++current_epoch_id_;
  }

  const auto *last_keyframe = keyframe_manager_.LastKeyframe();
  const auto decision = keyframe_selector_.Evaluate(input, last_keyframe, state_boundary);
  if (decision.create_keyframe)
  {
    auto &record = keyframe_manager_.Append(input, current_epoch_id_, decision.commit_eligible);
    if (config_.descriptor.enable_scan_context && record.pointcloud_ready && record.keyframe_cloud &&
        !record.keyframe_cloud->empty())
    {
      const auto descriptor_result = descriptor_builder_.Build(*record.keyframe_cloud);
      record.descriptor_ready = descriptor_result.ready;
      if (descriptor_result.ready)
      {
        record.descriptor = descriptor_result.descriptor;
      }
    }
    const auto update = submap_manager_.OnAcceptedKeyframe(record, state_boundary, previous_state);
    if (update.active_submap_id != kInvalidArchiveId)
    {
      record.submap_id = update.active_submap_id;
    }
    status_.last_frame_created_keyframe = true;
    status_.last_frame_descriptor_ready = record.descriptor_ready;
    status_.last_keyframe_reason = decision.reason;
    status_.last_frame_opened_new_submap = update.opened_new_submap;
    status_.last_submap_closing_reason = update.closing_reason;
  }

  last_runtime_state_ = input.runtime_snapshot.state;
  has_last_runtime_state_ = true;
  UpdateStatusSummary();
}

const std::vector<KeyframeRecord> &ArchiveSupervisor::Keyframes() const
{
  return keyframe_manager_.Records();
}

const std::vector<SubmapRecord> &ArchiveSupervisor::Submaps() const
{
  return submap_manager_.Records();
}

std::size_t ArchiveSupervisor::KeyframeCount() const
{
  return keyframe_manager_.Size();
}

std::size_t ArchiveSupervisor::SubmapCount() const
{
  return submap_manager_.Size();
}

std::uint64_t ArchiveSupervisor::CurrentEpochId() const
{
  return current_epoch_id_;
}

const ArchiveStatusSummary &ArchiveSupervisor::Status() const
{
  return status_;
}

std::vector<fast_livo::place::PlaceEntry> ArchiveSupervisor::BuildCommittedPlaceEntries() const
{
  const auto verification_entries = BuildCommittedVerificationEntries();
  std::vector<fast_livo::place::PlaceEntry> entries;
  entries.reserve(verification_entries.size());
  for (const auto &record : verification_entries)
  {
    fast_livo::place::PlaceEntry entry;
    entry.keyframe_id = record.keyframe_id;
    entry.keyframe_index = record.keyframe_index;
    entry.frame_num = record.frame_num;
    entry.submap_id = record.submap_id;
    entry.map_epoch_id = record.map_epoch_id;
    entry.stamp = record.stamp;
    entry.T_w_l = record.T_w_l;
    entry.travel_distance_m = record.travel_distance_m;
    entry.runtime_snapshot = record.runtime_snapshot;
    entry.is_committed = record.is_committed;
    entry.descriptor_ready = record.descriptor_ready;
    entry.descriptor = record.descriptor;
    entries.push_back(std::move(entry));
  }
  return entries;
}

std::vector<fast_livo::place::VerificationEntry> ArchiveSupervisor::BuildCommittedVerificationEntries() const
{
  std::vector<fast_livo::place::VerificationEntry> entries;
  entries.reserve(keyframe_manager_.Size());
  for (const auto &record : keyframe_manager_.Records())
  {
    if (!record.is_committed ||
        !record.descriptor_ready ||
        record.runtime_snapshot.state != fast_livo::runtime::RuntimeState::kTracking)
    {
      continue;
    }

    fast_livo::place::VerificationEntry entry;
    entry.keyframe_id = record.id;
    entry.keyframe_index = record.id;
    entry.frame_num = record.frame_num;
    entry.submap_id = record.submap_id;
    entry.map_epoch_id = record.map_epoch_id;
    entry.stamp = record.stamp;
    entry.T_w_l = record.T_w_l;
    entry.runtime_snapshot = record.runtime_snapshot;
    entry.is_committed = record.is_committed;
    entry.descriptor_ready = record.descriptor_ready;
    entry.descriptor = record.descriptor;
    entry.keyframe_cloud = record.keyframe_cloud;
    entries.push_back(std::move(entry));
  }

  std::sort(entries.begin(), entries.end(), [](const auto &lhs, const auto &rhs) {
    return lhs.keyframe_id < rhs.keyframe_id;
  });

  double accumulated_travel = 0.0;
  for (std::size_t i = 0; i < entries.size(); ++i)
  {
    if (i > 0)
    {
      accumulated_travel += (entries[i].T_w_l.block<3, 1>(0, 3) - entries[i - 1].T_w_l.block<3, 1>(0, 3)).norm();
    }
    entries[i].travel_distance_m = accumulated_travel;
  }
  return entries;
}

bool ArchiveSupervisor::IsHealthyState(const fast_livo::runtime::RuntimeState state)
{
  return state == fast_livo::runtime::RuntimeState::kTracking;
}

void ArchiveSupervisor::UpdateStatusSummary()
{
  status_.total_keyframes = keyframe_manager_.Size();
  status_.total_submaps = submap_manager_.Size();
  status_.current_epoch_id = current_epoch_id_;
  status_.committed_keyframes = 0;
  status_.provisional_keyframes = 0;
  status_.descriptor_ready_keyframes = 0;
  status_.descriptor_failed_keyframes = 0;
  for (const auto &keyframe : keyframe_manager_.Records())
  {
    if (keyframe.is_committed)
    {
      ++status_.committed_keyframes;
    }
    else
    {
      ++status_.provisional_keyframes;
    }

    if (keyframe.pointcloud_ready)
    {
      if (keyframe.descriptor_ready)
      {
        ++status_.descriptor_ready_keyframes;
      }
      else if (config_.descriptor.enable_scan_context)
      {
        ++status_.descriptor_failed_keyframes;
      }
    }
  }

  status_.committed_submaps = 0;
  status_.provisional_submaps = 0;
  for (const auto &submap : submap_manager_.Records())
  {
    if (submap.is_committed)
    {
      ++status_.committed_submaps;
    }
    else
    {
      ++status_.provisional_submaps;
    }
  }
}

} // namespace fast_livo::submap
