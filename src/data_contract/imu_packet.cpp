#include "fast_livo/data_contract/imu_packet.h"

#include <cmath>
#include <sstream>

namespace fast_livo::data_contract
{

bool ImuPacket::HasFiniteMeasurement() const
{
  for (int axis = 0; axis < 3; ++axis)
  {
    if (!std::isfinite(angular_velocity_xyz[axis]) ||
        !std::isfinite(linear_acceleration_xyz[axis]))
    {
      return false;
    }
  }
  return true;
}

ImuContinuityReport EvaluateImuContinuity(
    const ImuPacket *previous,
    const ImuPacket &current,
    const int64_t gap_threshold_ns)
{
  ImuContinuityReport report;
  report.gap_threshold_ns = gap_threshold_ns;
  report.has_previous = previous != nullptr;

  if (previous == nullptr)
  {
    return report;
  }

  report.delta_ns = current.stamp_ns - previous->stamp_ns;
  report.is_monotonic = report.delta_ns > 0;
  report.has_large_gap = report.delta_ns > gap_threshold_ns;
  return report;
}

std::string ImuContinuityReport::Summary() const
{
  std::ostringstream stream;
  stream << "has_previous=" << has_previous
         << ", monotonic=" << is_monotonic
         << ", large_gap=" << has_large_gap
         << ", delta_ns=" << delta_ns
         << ", gap_threshold_ns=" << gap_threshold_ns;
  return stream.str();
}

} // namespace fast_livo::data_contract
