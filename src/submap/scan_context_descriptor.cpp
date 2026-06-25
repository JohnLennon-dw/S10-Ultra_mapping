#include "fast_livo/submap/scan_context_descriptor.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

namespace fast_livo::submap
{
namespace
{
constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;

struct VoxelKey
{
  int x = 0;
  int y = 0;
  int z = 0;

  bool operator==(const VoxelKey &other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  std::size_t operator()(const VoxelKey &key) const noexcept
  {
    std::size_t seed = static_cast<std::size_t>(key.x);
    seed ^= static_cast<std::size_t>(key.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= static_cast<std::size_t>(key.z) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;
  }
};

bool isFinitePoint(const PointType &point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

VoxelKey makeVoxelKey(const PointType &point, const float voxel_size)
{
  return {
      static_cast<int>(std::floor(point.x / voxel_size)),
      static_cast<int>(std::floor(point.y / voxel_size)),
      static_cast<int>(std::floor(point.z / voxel_size))};
}

std::vector<PointType> compactByVoxel(const PointCloudXYZI &cloud, const float voxel_size)
{
  if (voxel_size <= 0.0f)
  {
    return std::vector<PointType>(cloud.points.begin(), cloud.points.end());
  }

  std::unordered_map<VoxelKey, PointType, VoxelKeyHash> voxel_points;
  voxel_points.reserve(cloud.points.size());
  for (const auto &point : cloud.points)
  {
    if (!isFinitePoint(point))
    {
      continue;
    }
    const auto key = makeVoxelKey(point, voxel_size);
    auto iter = voxel_points.find(key);
    if (iter == voxel_points.end() || point.z > iter->second.z)
    {
      voxel_points[key] = point;
    }
  }

  std::vector<PointType> compacted;
  compacted.reserve(voxel_points.size());
  for (const auto &entry : voxel_points)
  {
    compacted.push_back(entry.second);
  }
  return compacted;
}
} // namespace

ScanContextDescriptor::ScanContextDescriptor(const DescriptorConfig &config)
{
  Configure(config);
}

void ScanContextDescriptor::Configure(const DescriptorConfig &config)
{
  config_ = config;
}

ScanContextBuildResult ScanContextDescriptor::Build(const PointCloudXYZI &cloud) const
{
  ScanContextBuildResult result;
  if (!config_.enable_scan_context || config_.ring_num < 1 || config_.sector_num < 1 || config_.max_radius_m <= 0.0 || cloud.empty())
  {
    return result;
  }

  Eigen::MatrixXf descriptor =
      Eigen::MatrixXf::Constant(config_.ring_num, config_.sector_num, std::numeric_limits<float>::lowest());
  Eigen::ArrayXX<bool> touched = Eigen::ArrayXX<bool>::Constant(config_.ring_num, config_.sector_num, false);

  const auto compacted_points = compactByVoxel(cloud, static_cast<float>(config_.downsample_voxel_m));
  std::size_t valid_points = 0;
  for (const auto &point : compacted_points)
  {
    if (!isFinitePoint(point))
    {
      continue;
    }

    const float range_xy = std::hypot(point.x, point.y);
    if (range_xy <= 1e-6f || range_xy > static_cast<float>(config_.max_radius_m))
    {
      continue;
    }

    float angle = std::atan2(point.y, point.x);
    if (angle < 0.0f)
    {
      angle += kTwoPi;
    }

    const int ring_idx = std::min(config_.ring_num - 1,
                                  static_cast<int>((range_xy / static_cast<float>(config_.max_radius_m)) * static_cast<float>(config_.ring_num)));
    const int sector_idx = std::min(config_.sector_num - 1,
                                    static_cast<int>((angle / kTwoPi) * static_cast<float>(config_.sector_num)));

    descriptor(ring_idx, sector_idx) = std::max(descriptor(ring_idx, sector_idx), point.z);
    touched(ring_idx, sector_idx) = true;
    ++valid_points;
  }

  if (valid_points == 0)
  {
    return result;
  }

  for (int row = 0; row < descriptor.rows(); ++row)
  {
    for (int col = 0; col < descriptor.cols(); ++col)
    {
      if (!touched(row, col))
      {
        descriptor(row, col) = 0.0f;
      }
    }
  }

  result.ready = true;
  result.descriptor = std::move(descriptor);
  return result;
}

} // namespace fast_livo::submap
