#include "fast_livo/diagnostics/runtime_state_diagnostics.h"
#include "fast_livo/runtime/runtime_state_machine.h"

#include <gtest/gtest.h>

using fast_livo::runtime::RuntimeState;
using fast_livo::runtime::RuntimeStateInputs;
using fast_livo::runtime::RuntimeStateMachine;
using fast_livo::runtime::RuntimeStateMachineConfig;

namespace
{
RuntimeStateInputs MakeHealthyTrackingInputs()
{
  RuntimeStateInputs inputs;
  inputs.lidar_contract_ready = true;
  inputs.imu_contract_ready = true;
  inputs.alignment_complete = true;
  inputs.measurement_available = true;
  inputs.measurement_reliable = true;
  inputs.measurement_frozen = false;
  inputs.lidar_contract_valid = true;
  inputs.imu_contract_valid = true;
  inputs.effective_feature_num = 1234;
  inputs.average_residual = 0.0123;
  return inputs;
}
} // namespace

TEST(RuntimeStateTransitionTest, AdvancesFromInitToAligningToTracking)
{
  RuntimeStateMachine machine;

  RuntimeStateInputs waiting_inputs;
  auto transition = machine.Update(waiting_inputs);
  EXPECT_EQ(machine.snapshot().state, RuntimeState::kInit);
  EXPECT_EQ(transition.reason, "waiting_for_input_contract");

  RuntimeStateInputs aligning_inputs;
  aligning_inputs.lidar_contract_ready = true;
  aligning_inputs.imu_contract_ready = true;
  transition = machine.Update(aligning_inputs);
  EXPECT_EQ(machine.snapshot().state, RuntimeState::kAligning);
  EXPECT_EQ(transition.reason, "initial_alignment");
  EXPECT_TRUE(transition.changed);

  transition = machine.Update(MakeHealthyTrackingInputs());
  EXPECT_EQ(machine.snapshot().state, RuntimeState::kTracking);
  EXPECT_EQ(transition.reason, "tracking");
  EXPECT_TRUE(transition.changed);
}

TEST(RuntimeStateTransitionTest, DegradedStateCanRecoverBackToTracking)
{
  RuntimeStateMachine machine;
  machine.Update(MakeHealthyTrackingInputs());

  auto degraded_inputs = MakeHealthyTrackingInputs();
  degraded_inputs.measurement_reliable = false;
  degraded_inputs.reason_hint = "weak_constraints";
  auto transition = machine.Update(degraded_inputs);

  EXPECT_EQ(machine.snapshot().state, RuntimeState::kDegraded);
  EXPECT_EQ(transition.reason, "weak_constraints");
  EXPECT_EQ(machine.snapshot().consecutive_degraded_frames, 1);

  transition = machine.Update(MakeHealthyTrackingInputs());
  EXPECT_EQ(machine.snapshot().state, RuntimeState::kTracking);
  EXPECT_EQ(machine.snapshot().consecutive_degraded_frames, 0);
  EXPECT_EQ(transition.reason, "tracking");
}

TEST(RuntimeStateTransitionTest, PersistentDegradedFramesPromoteToLost)
{
  RuntimeStateMachine machine;
  RuntimeStateMachineConfig config;
  config.lost_after_degraded_frames = 2;
  config.recover_after_healthy_tracking_frames = 1;
  config.recovery_hold_map_frames = 0;
  machine.Configure(config);
  machine.Update(MakeHealthyTrackingInputs());

  auto degraded_inputs = MakeHealthyTrackingInputs();
  degraded_inputs.measurement_reliable = false;
  degraded_inputs.reason_hint = "weak_constraints";

  machine.Update(degraded_inputs);
  const auto transition = machine.Update(degraded_inputs);

  EXPECT_EQ(machine.snapshot().state, RuntimeState::kLost);
  EXPECT_EQ(transition.reason, "persistent_weak_constraints");
}

TEST(RuntimeStateTransitionTest, LostStateCanRecoverAndSummaryMatchesSnapshot)
{
  RuntimeStateMachine machine;
  RuntimeStateMachineConfig config;
  config.lost_after_degraded_frames = 1;
  config.recover_after_healthy_tracking_frames = 1;
  config.recovery_hold_map_frames = 0;
  machine.Configure(config);
  machine.Update(MakeHealthyTrackingInputs());

  auto degraded_inputs = MakeHealthyTrackingInputs();
  degraded_inputs.measurement_reliable = false;
  degraded_inputs.reason_hint = "weak_constraints";
  machine.Update(degraded_inputs);
  ASSERT_EQ(machine.snapshot().state, RuntimeState::kLost);

  const auto transition = machine.Update(MakeHealthyTrackingInputs());
  EXPECT_EQ(machine.snapshot().state, RuntimeState::kTracking);
  EXPECT_EQ(transition.reason, "tracking_recovered");

  const auto summary = fast_livo::diagnostics::BuildRuntimeStateSummaryMessage(machine.snapshot());
  EXPECT_NE(summary.data.find("state=TRACKING"), std::string::npos);
  EXPECT_NE(summary.data.find("reason=tracking_recovered"), std::string::npos);
  EXPECT_NE(summary.data.find("effective_feature_num=1234"), std::string::npos);
}
