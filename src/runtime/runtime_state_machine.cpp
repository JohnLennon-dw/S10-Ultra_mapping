#include "fast_livo/runtime/runtime_state_machine.h"

#include <utility>

namespace fast_livo::runtime
{

void RuntimeStateMachine::Configure(const RuntimeStateMachineConfig &config)
{
  config_ = config;
}

const RuntimeStateSnapshot &RuntimeStateMachine::snapshot() const
{
  return snapshot_;
}

RuntimeState RuntimeStateMachine::computeBaseState(const RuntimeStateInputs &inputs, std::string *reason) const
{
  if (!inputs.lidar_contract_ready || !inputs.imu_contract_ready)
  {
    *reason = "waiting_for_input_contract";
    return RuntimeState::kInit;
  }

  if (!inputs.alignment_complete)
  {
    *reason = "initial_alignment";
    return RuntimeState::kAligning;
  }

  if (!inputs.lidar_contract_valid)
  {
    *reason = "invalid_lidar_contract";
    return RuntimeState::kFrozen;
  }

  if (!inputs.imu_contract_valid || inputs.severe_input_issue)
  {
    *reason = inputs.reason_hint.empty() ? "imu_time_anomaly" : inputs.reason_hint;
    return RuntimeState::kFrozen;
  }

  if (inputs.measurement_frozen)
  {
    *reason = "occlusion_guard";
    return RuntimeState::kFrozen;
  }

  if (inputs.measurement_available && !inputs.measurement_reliable)
  {
    *reason = inputs.reason_hint.empty() ? "weak_constraints" : inputs.reason_hint;
    return RuntimeState::kDegraded;
  }

  *reason = "tracking";
  return RuntimeState::kTracking;
}

RuntimeStateTransition RuntimeStateMachine::Update(const RuntimeStateInputs &inputs)
{
  RuntimeStateTransition transition;
  transition.from = snapshot_.state;

  snapshot_.effective_feature_num = inputs.effective_feature_num;
  snapshot_.average_residual = inputs.average_residual;
  snapshot_.lidar_contract_ready = inputs.lidar_contract_ready;
  snapshot_.imu_contract_ready = inputs.imu_contract_ready;
  snapshot_.lidar_contract_valid = inputs.lidar_contract_valid;
  snapshot_.lidar_contract_monotonic = inputs.lidar_contract_monotonic;
  snapshot_.imu_contract_valid = inputs.imu_contract_valid;
  snapshot_.imu_contract_monotonic = inputs.imu_contract_monotonic;
  snapshot_.imu_large_gap = inputs.imu_large_gap;
  snapshot_.measurement_available = inputs.measurement_available;
  snapshot_.measurement_reliable = inputs.measurement_reliable;
  snapshot_.measurement_frozen = inputs.measurement_frozen;
  snapshot_.severe_input_issue = inputs.severe_input_issue;

  std::string base_reason;
  const RuntimeState base_state = computeBaseState(inputs, &base_reason);
  const auto maybe_promote_to_lost = [&](RuntimeState state, std::string *reason) {
    if (state == RuntimeState::kDegraded &&
        config_.lost_after_degraded_frames > 0 &&
        snapshot_.consecutive_degraded_frames >= config_.lost_after_degraded_frames)
    {
      snapshot_.recovery_hold_remaining_frames = 0;
      *reason = "persistent_weak_constraints";
      return RuntimeState::kLost;
    }
    if (state == RuntimeState::kFrozen &&
        config_.lost_after_frozen_frames > 0 &&
        snapshot_.consecutive_frozen_frames >= config_.lost_after_frozen_frames)
    {
      snapshot_.recovery_hold_remaining_frames = 0;
      *reason = "persistent_frozen_updates";
      return RuntimeState::kLost;
    }
    return state;
  };

  if (base_state == RuntimeState::kTracking)
  {
    snapshot_.consecutive_degraded_frames = 0;
    snapshot_.consecutive_frozen_frames = 0;
    snapshot_.consecutive_healthy_tracking_frames++;
  }
  else if (base_state == RuntimeState::kDegraded)
  {
    snapshot_.consecutive_degraded_frames++;
    snapshot_.consecutive_frozen_frames = 0;
    snapshot_.consecutive_healthy_tracking_frames = 0;
  }
  else if (base_state == RuntimeState::kFrozen)
  {
    snapshot_.consecutive_frozen_frames++;
    snapshot_.consecutive_degraded_frames = 0;
    snapshot_.consecutive_healthy_tracking_frames = 0;
  }
  else
  {
    snapshot_.consecutive_degraded_frames = 0;
    snapshot_.consecutive_frozen_frames = 0;
    snapshot_.consecutive_healthy_tracking_frames = 0;
  }

  RuntimeState next_state = base_state;
  std::string next_reason = base_reason;

  if (snapshot_.state == RuntimeState::kLost)
  {
    if (base_state == RuntimeState::kTracking)
    {
      if (config_.recover_after_healthy_tracking_frames > 0 &&
          snapshot_.consecutive_healthy_tracking_frames < config_.recover_after_healthy_tracking_frames)
      {
        next_state = RuntimeState::kLost;
        next_reason = "waiting_tracking_recovery";
      }
      else if (config_.recovery_hold_map_frames > 0)
      {
        snapshot_.recovery_hold_remaining_frames = config_.recovery_hold_map_frames;
        next_state = RuntimeState::kRecovering;
        next_reason = "recovery_hold";
      }
      else
      {
        snapshot_.recovery_hold_remaining_frames = 0;
        next_state = RuntimeState::kTracking;
        next_reason = "tracking_recovered";
      }
    }
    else
    {
      next_state = RuntimeState::kLost;
      next_reason = snapshot_.reason.empty() ? "lost_hold" : snapshot_.reason;
    }
  }
  else if (snapshot_.state == RuntimeState::kRecovering)
  {
    if (base_state == RuntimeState::kTracking)
    {
      if (snapshot_.recovery_hold_remaining_frames > 1)
      {
        --snapshot_.recovery_hold_remaining_frames;
        next_state = RuntimeState::kRecovering;
        next_reason = "recovery_hold";
      }
      else
      {
        snapshot_.recovery_hold_remaining_frames = 0;
        next_state = RuntimeState::kTracking;
        next_reason = "tracking_recovered";
      }
    }
    else
    {
      snapshot_.recovery_hold_remaining_frames = 0;
      next_state = maybe_promote_to_lost(base_state, &base_reason);
      next_reason = base_reason;
    }
  }
  else
  {
    snapshot_.recovery_hold_remaining_frames = 0;
    next_state = maybe_promote_to_lost(base_state, &base_reason);
    next_reason = base_reason;
  }

  snapshot_.state = next_state;
  snapshot_.reason = next_reason;

  transition.to = snapshot_.state;
  transition.reason = snapshot_.reason;
  transition.changed = transition.from != transition.to;
  return transition;
}

} // namespace fast_livo::runtime
