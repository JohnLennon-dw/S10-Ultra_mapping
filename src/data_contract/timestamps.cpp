#include "fast_livo/data_contract/timestamps.h"

#include <cmath>
#include <limits>
#include <sstream>

namespace fast_livo::data_contract
{

int64_t ToNanoseconds(const double value, const TimestampUnit unit)
{
  if (!std::isfinite(value))
  {
    return 0;
  }

  double scaled_value = 0.0;
  switch (unit)
  {
    case TimestampUnit::kSeconds:
      scaled_value = value * 1.0e9;
      break;
    case TimestampUnit::kMilliseconds:
      scaled_value = value * 1.0e6;
      break;
    case TimestampUnit::kMicroseconds:
      scaled_value = value * 1.0e3;
      break;
    case TimestampUnit::kNanoseconds:
      scaled_value = value;
      break;
    case TimestampUnit::kUnknown:
    default:
      return 0;
  }

  if (scaled_value > static_cast<double>(std::numeric_limits<int64_t>::max()))
  {
    return std::numeric_limits<int64_t>::max();
  }
  if (scaled_value < static_cast<double>(std::numeric_limits<int64_t>::min()))
  {
    return std::numeric_limits<int64_t>::min();
  }

  return static_cast<int64_t>(std::llround(scaled_value));
}

double ToSeconds(const int64_t nanoseconds)
{
  return static_cast<double>(nanoseconds) * 1.0e-9;
}

const char *ToString(const TimestampUnit unit)
{
  switch (unit)
  {
    case TimestampUnit::kSeconds:
      return "seconds";
    case TimestampUnit::kMilliseconds:
      return "milliseconds";
    case TimestampUnit::kMicroseconds:
      return "microseconds";
    case TimestampUnit::kNanoseconds:
      return "nanoseconds";
    case TimestampUnit::kUnknown:
    default:
      return "unknown";
  }
}

std::string TimestampConsistencyReport::Summary() const
{
  std::ostringstream stream;
  stream << "header_valid=" << header_time_is_valid
         << ", relative=" << point_time_is_relative
         << ", monotonic=" << point_time_is_monotonic
         << ", reordered=" << point_time_was_reordered
         << ", negative_offsets=" << has_negative_offsets
         << ", invalid_points=" << invalid_point_count
         << ", out_of_order=" << out_of_order_count
         << ", min_time_ns=" << min_point_time_ns
         << ", max_time_ns=" << max_point_time_ns;
  return stream.str();
}

} // namespace fast_livo::data_contract
