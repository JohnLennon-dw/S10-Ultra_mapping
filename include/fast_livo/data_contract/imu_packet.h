#ifndef FAST_LIVO_DATA_CONTRACT_IMU_PACKET_H_
#define FAST_LIVO_DATA_CONTRACT_IMU_PACKET_H_

#include <cstdint>
#include <string>

namespace fast_livo::data_contract
{

struct ImuPacket
{
  int64_t stamp_ns = 0;
  double angular_velocity_xyz[3] = {0.0, 0.0, 0.0};
  double linear_acceleration_xyz[3] = {0.0, 0.0, 0.0};
  bool is_time_valid = true;

  bool HasFiniteMeasurement() const;
};

struct ImuContinuityReport
{
  bool has_previous = false;
  bool is_monotonic = true;
  bool has_large_gap = false;
  int64_t delta_ns = 0;
  int64_t gap_threshold_ns = 0;

  std::string Summary() const;
};

ImuContinuityReport EvaluateImuContinuity(
    const ImuPacket *previous,
    const ImuPacket &current,
    int64_t gap_threshold_ns);

} // namespace fast_livo::data_contract

#endif // FAST_LIVO_DATA_CONTRACT_IMU_PACKET_H_
