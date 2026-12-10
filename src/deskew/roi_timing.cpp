#include "fast_livo/deskew/roi_timing.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace fast_livo::deskew
{
namespace
{
std::uint16_t GroupKey(const RoiPointTiming &timing)
{
  return static_cast<std::uint16_t>((static_cast<std::uint16_t>(timing.exposure_id) << 8U) |
                                    static_cast<std::uint16_t>(timing.roi_id));
}
} // namespace

std::int64_t SecondsToNanoseconds(const double seconds)
{
  return static_cast<std::int64_t>(std::llround(seconds * 1.0e9));
}

double NanosecondsToSeconds(const std::int64_t nanoseconds)
{
  return static_cast<double>(nanoseconds) * 1.0e-9;
}

void RecomputeRoiSampleStarts(std::vector<RoiPointTiming> &timing)
{
  std::unordered_map<std::uint16_t, std::int64_t> group_start_ns;
  group_start_ns.reserve(timing.size());
  for (const auto &point_timing : timing)
  {
    const std::uint16_t key = GroupKey(point_timing);
    auto iter = group_start_ns.find(key);
    if (iter == group_start_ns.end())
    {
      group_start_ns.emplace(key, point_timing.point_absolute_time_ns);
    }
    else
    {
      iter->second = std::min(iter->second, point_timing.point_absolute_time_ns);
    }
  }

  for (auto &point_timing : timing)
  {
    const std::int64_t roi_start_ns = group_start_ns[GroupKey(point_timing)];
    point_timing.roi_sample_time_ns = roi_start_ns;
    point_timing.point_offset_inside_roi_ns =
        point_timing.point_absolute_time_ns - point_timing.roi_sample_time_ns;
  }
}

bool ValidateRoiTiming(const std::vector<RoiPointTiming> &timing,
                       const std::size_t expected_point_count,
                       std::string *reason)
{
  const auto set_reason = [reason](const std::string &message) {
    if (reason != nullptr) *reason = message;
  };

  if (timing.size() != expected_point_count)
  {
    set_reason("sidecar length does not match point cloud length");
    return false;
  }
  if (timing.empty())
  {
    set_reason("sidecar is empty");
    return false;
  }

  for (std::size_t i = 0; i < timing.size(); ++i)
  {
    const auto &point_timing = timing[i];
    if (point_timing.point_absolute_time_ns <= 0)
    {
      set_reason("non-positive point absolute time");
      return false;
    }
    if (point_timing.roi_sample_time_ns <= 0)
    {
      set_reason("non-positive ROI sample time");
      return false;
    }
    if (point_timing.point_absolute_time_ns < point_timing.roi_sample_time_ns)
    {
      set_reason("point absolute time precedes ROI sample time");
      return false;
    }
    const std::int64_t expected_offset =
        point_timing.point_absolute_time_ns - point_timing.roi_sample_time_ns;
    if (point_timing.point_offset_inside_roi_ns != expected_offset)
    {
      set_reason("point offset does not match absolute-minus-ROI-sample formula");
      return false;
    }
    if (point_timing.original_point_index > std::numeric_limits<std::uint32_t>::max())
    {
      set_reason("original point index is out of range");
      return false;
    }
  }
  set_reason("");
  return true;
}

RoiTimingSummary SummarizeRoiTiming(const std::vector<RoiPointTiming> &timing,
                                    const std::int64_t reference_time_ns)
{
  RoiTimingSummary summary;
  summary.point_count = timing.size();
  if (timing.empty())
  {
    return summary;
  }

  std::unordered_set<std::uint16_t> groups;
  groups.reserve(timing.size());
  summary.min_point_time_ns = timing.front().point_absolute_time_ns;
  summary.max_point_time_ns = timing.front().point_absolute_time_ns;
  summary.min_reference_offset_ns = timing.front().point_absolute_time_ns - reference_time_ns;
  summary.max_reference_offset_ns = summary.min_reference_offset_ns;

  for (const auto &point_timing : timing)
  {
    groups.insert(GroupKey(point_timing));
    summary.min_point_time_ns = std::min(summary.min_point_time_ns, point_timing.point_absolute_time_ns);
    summary.max_point_time_ns = std::max(summary.max_point_time_ns, point_timing.point_absolute_time_ns);
    const std::int64_t offset_ns = point_timing.point_absolute_time_ns - reference_time_ns;
    summary.min_reference_offset_ns = std::min(summary.min_reference_offset_ns, offset_ns);
    summary.max_reference_offset_ns = std::max(summary.max_reference_offset_ns, offset_ns);
  }
  summary.group_count = groups.size();
  return summary;
}

} // namespace fast_livo::deskew
