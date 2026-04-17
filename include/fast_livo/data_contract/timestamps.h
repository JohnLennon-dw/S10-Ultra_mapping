#ifndef FAST_LIVO_DATA_CONTRACT_TIMESTAMPS_H_
#define FAST_LIVO_DATA_CONTRACT_TIMESTAMPS_H_

#include <cstddef>
#include <cstdint>
#include <string>

namespace fast_livo::data_contract
{

enum class TimestampUnit : std::uint8_t
{
  kUnknown = 0,
  kSeconds,
  kMilliseconds,
  kMicroseconds,
  kNanoseconds
};

int64_t ToNanoseconds(double value, TimestampUnit unit);
double ToSeconds(int64_t nanoseconds);
const char *ToString(TimestampUnit unit);

struct TimestampConsistencyReport
{
  bool header_time_is_valid = false;
  bool point_time_is_relative = false;
  bool point_time_is_monotonic = true;
  bool point_time_was_reordered = false;
  bool has_negative_offsets = false;
  std::size_t invalid_point_count = 0;
  std::size_t out_of_order_count = 0;
  int64_t header_time_ns = 0;
  int64_t min_point_time_ns = 0;
  int64_t max_point_time_ns = 0;

  std::string Summary() const;
};

} // namespace fast_livo::data_contract

#endif // FAST_LIVO_DATA_CONTRACT_TIMESTAMPS_H_
