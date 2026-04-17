#ifndef FAST_LIVO_RUNTIME_RUNTIME_STATE_MACHINE_H_
#define FAST_LIVO_RUNTIME_RUNTIME_STATE_MACHINE_H_

#include "fast_livo/runtime/runtime_state.h"
#include <string>

namespace fast_livo::runtime
{

struct RuntimeStateMachineConfig
{
  int lost_after_degraded_frames = 12;
  int lost_after_frozen_frames = 20;
  int recover_after_healthy_tracking_frames = 3;
  int recovery_hold_map_frames = 5;
};

struct RuntimeStateInputs
{
  bool lidar_contract_ready = false;
  bool imu_contract_ready = false;
  bool alignment_complete = false;
  bool measurement_available = false;
  bool measurement_reliable = true;
  bool measurement_frozen = false;
  bool lidar_contract_monotonic = true;
  bool lidar_contract_valid = true;
  bool imu_contract_monotonic = true;
  bool imu_contract_valid = true;
  bool imu_large_gap = false;
  bool severe_input_issue = false;
  int effective_feature_num = 0;
  double average_residual = 0.0;
  std::string reason_hint;
};

struct RuntimeStateTransition
{
  bool changed = false;
  RuntimeState from = RuntimeState::kInit;
  RuntimeState to = RuntimeState::kInit;
  std::string reason;
};

class RuntimeStateMachine
{
public:
  RuntimeStateMachine() = default;

  void Configure(const RuntimeStateMachineConfig &config);
  RuntimeStateTransition Update(const RuntimeStateInputs &inputs);
  const RuntimeStateSnapshot &snapshot() const;

private:
  RuntimeState computeBaseState(const RuntimeStateInputs &inputs, std::string *reason) const;

  RuntimeStateMachineConfig config_;
  RuntimeStateSnapshot snapshot_;
};

} // namespace fast_livo::runtime

#endif
