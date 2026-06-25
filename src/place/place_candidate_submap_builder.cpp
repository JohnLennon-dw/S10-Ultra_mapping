#include "fast_livo/place/place_candidate_submap_builder.h"

#include <algorithm>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

namespace fast_livo::place
{

PlaceCandidateSubmapBuilder::PlaceCandidateSubmapBuilder(const VerificationConfig &config)
    : config_(config)
{
}

std::optional<CandidateVerificationSubmap> PlaceCandidateSubmapBuilder::Build(
    const std::uint64_t submap_id,
    const std::vector<VerificationEntry> &entries) const
{
  std::vector<const VerificationEntry *> members;
  members.reserve(entries.size());
  for (const auto &entry : entries)
  {
    if (entry.submap_id == submap_id &&
        entry.is_committed &&
        entry.descriptor_ready &&
        entry.runtime_snapshot.state == fast_livo::runtime::RuntimeState::kTracking &&
        entry.keyframe_cloud &&
        !entry.keyframe_cloud->empty())
    {
      members.push_back(&entry);
    }
  }

  if (members.empty())
  {
    return std::nullopt;
  }

  std::sort(members.begin(), members.end(), [](const auto *lhs, const auto *rhs) {
    return lhs->keyframe_id < rhs->keyframe_id;
  });

  CandidateVerificationSubmap submap;
  submap.submap_id = submap_id;
  submap.anchor_keyframe_id = members.front()->keyframe_id;
  submap.map_epoch_id = members.front()->map_epoch_id;
  submap.T_w_anchor = members.front()->T_w_l;
  submap.cloud.reset(new PointCloudXYZI());

  const Eigen::Matrix4d T_anchor_w = submap.T_w_anchor.inverse();
  for (const auto *member : members)
  {
    submap.keyframe_ids.push_back(member->keyframe_id);
    PointCloudXYZI transformed;
    const Eigen::Matrix4d T_anchor_member = T_anchor_w * member->T_w_l;
    pcl::transformPointCloudWithNormals(*member->keyframe_cloud, transformed, T_anchor_member.cast<float>());
    *submap.cloud += transformed;
  }

  if (config_.candidate_submap_voxel_m > 0.0 && !submap.cloud->empty())
  {
    pcl::VoxelGrid<PointType> voxel;
    voxel.setLeafSize(static_cast<float>(config_.candidate_submap_voxel_m),
                      static_cast<float>(config_.candidate_submap_voxel_m),
                      static_cast<float>(config_.candidate_submap_voxel_m));
    voxel.setInputCloud(submap.cloud);
    PointCloudXYZI downsampled;
    voxel.filter(downsampled);
    *submap.cloud = downsampled;
  }

  if (submap.cloud->empty())
  {
    return std::nullopt;
  }
  return submap;
}

} // namespace fast_livo::place
