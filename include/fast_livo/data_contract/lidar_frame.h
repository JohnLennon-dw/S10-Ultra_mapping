#ifndef FAST_LIVO_DATA_CONTRACT_LIDAR_FRAME_H_
#define FAST_LIVO_DATA_CONTRACT_LIDAR_FRAME_H_

#include <cstdint>
#include <string>
#include <vector>

#include "fast_livo/data_contract/timestamps.h"

namespace fast_livo::data_contract
{

struct LidarPoint
{
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
  std::uint8_t roi = 0;
  std::uint16_t row = 0;
  std::uint16_t col = 0;
  int64_t point_time_ns = 0;
  bool time_is_valid = true;
};

struct LidarFrame
{
  int64_t header_time_ns = 0;
  std::string source_frame_id;
  TimestampUnit original_point_unit = TimestampUnit::kUnknown;
  bool point_time_is_relative = false;
  bool point_time_was_reordered = false;
  std::vector<LidarPoint> points;

  TimestampConsistencyReport BuildTimingReport() const;
};

} // namespace fast_livo::data_contract

#endif // FAST_LIVO_DATA_CONTRACT_LIDAR_FRAME_H_
