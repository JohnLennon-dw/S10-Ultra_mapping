#include "fast_livo/data_contract/lidar_frame.h"

#include <limits>

namespace fast_livo::data_contract
{

TimestampConsistencyReport LidarFrame::BuildTimingReport() const
{
  TimestampConsistencyReport report;
  report.header_time_is_valid = header_time_ns > 0;
  report.header_time_ns = header_time_ns;
  report.point_time_is_relative = point_time_is_relative;
  report.point_time_was_reordered = point_time_was_reordered;

  if (points.empty())
  {
    return report;
  }

  report.min_point_time_ns = std::numeric_limits<int64_t>::max();
  report.max_point_time_ns = std::numeric_limits<int64_t>::min();

  bool first_valid_point = true;
  int64_t previous_point_time_ns = 0;

  for (const LidarPoint &point : points)
  {
    if (!point.time_is_valid)
    {
      ++report.invalid_point_count;
      continue;
    }

    report.min_point_time_ns = std::min(report.min_point_time_ns, point.point_time_ns);
    report.max_point_time_ns = std::max(report.max_point_time_ns, point.point_time_ns);

    if (!point_time_is_relative && report.header_time_is_valid &&
        point.point_time_ns < header_time_ns)
    {
      report.has_negative_offsets = true;
    }

    if (first_valid_point)
    {
      previous_point_time_ns = point.point_time_ns;
      first_valid_point = false;
      continue;
    }

    if (point.point_time_ns < previous_point_time_ns)
    {
      report.point_time_is_monotonic = false;
      ++report.out_of_order_count;
    }

    previous_point_time_ns = point.point_time_ns;
  }

  if (report.min_point_time_ns == std::numeric_limits<int64_t>::max())
  {
    report.min_point_time_ns = 0;
    report.max_point_time_ns = 0;
  }

  return report;
}

} // namespace fast_livo::data_contract
