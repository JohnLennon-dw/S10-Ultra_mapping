#ifndef FAST_LIVO_RUNTIME_RUNTIME_STATE_H_
#define FAST_LIVO_RUNTIME_RUNTIME_STATE_H_

#include <string>

namespace fast_livo::runtime
{

enum class RuntimeState
{
  kInit = 0,
  kAligning,
  kTracking,
  kRecovering,
  kDegraded,
  kFrozen,
  kLost,
};

const char *ToString(RuntimeState state);

struct RuntimeStateSnapshot
{
  RuntimeState state = RuntimeState::kInit;
  std::string reason = "boot";
  int consecutive_degraded_frames = 0;
  int consecutive_frozen_frames = 0;
  int consecutive_healthy_tracking_frames = 0;
  int recovery_hold_remaining_frames = 0;
  int effective_feature_num = 0;
  double average_residual = 0.0;
  bool lidar_contract_ready = false;
  bool imu_contract_ready = false;
  bool lidar_contract_valid = true;
  bool lidar_contract_monotonic = true;
  bool imu_contract_valid = true;
  bool imu_contract_monotonic = true;
  bool imu_large_gap = false;
  bool measurement_available = false;
  bool measurement_reliable = true;
  bool measurement_frozen = false;
  bool severe_input_issue = false;
};

} // namespace fast_livo::runtime

#endif
