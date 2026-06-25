#include "fast_livo/submap/submap_manager.h"

#include <gtest/gtest.h>

using fast_livo::runtime::RuntimeState;
using fast_livo::submap::KeyframeRecord;
using fast_livo::submap::SubmapAssemblyConfig;
using fast_livo::submap::SubmapClosingReason;
using fast_livo::submap::SubmapManager;

namespace
{
KeyframeRecord MakeKeyframe(const std::uint64_t id,
                            const std::uint64_t epoch_id,
                            const double stamp_sec,
                            const Eigen::Vector3d &translation,
                            const bool committed = true,
                            const RuntimeState state = RuntimeState::kTracking)
{
  KeyframeRecord record;
  record.id = id;
  record.map_epoch_id = epoch_id;
  record.stamp = rclcpp::Time(static_cast<std::int64_t>(stamp_sec * 1e9), RCL_ROS_TIME);
  record.T_w_l = Eigen::Matrix4d::Identity();
  record.T_w_l.block<3, 1>(0, 3) = translation;
  record.is_committed = committed;
  record.state = state;
  return record;
}
} // namespace

TEST(SubmapManagerTest, ClosesOnMaxKeyframes)
{
  SubmapManager manager;
  SubmapAssemblyConfig config;
  config.max_keyframes = 2;
  config.max_travel_m = 100.0;
  config.max_dt_sec = 100.0;
  manager.Configure(config);

  auto result = manager.OnAcceptedKeyframe(MakeKeyframe(1, 0, 1.0, Eigen::Vector3d::Zero()), false, RuntimeState::kTracking);
  EXPECT_TRUE(result.opened_new_submap);

  result = manager.OnAcceptedKeyframe(MakeKeyframe(2, 0, 2.0, Eigen::Vector3d(0.1, 0.0, 0.0)), false, RuntimeState::kTracking);
  EXPECT_FALSE(result.finalized_submap);

  result = manager.OnAcceptedKeyframe(MakeKeyframe(3, 0, 3.0, Eigen::Vector3d(0.2, 0.0, 0.0)), false, RuntimeState::kTracking);
  EXPECT_TRUE(result.finalized_submap);
  EXPECT_EQ(result.closing_reason, SubmapClosingReason::kMaxKeyframes);
  ASSERT_EQ(manager.Records().size(), 2U);
  EXPECT_EQ(manager.Records()[0].closing_reason, SubmapClosingReason::kMaxKeyframes);
}

TEST(SubmapManagerTest, ClosesOnTravelAndDtThresholds)
{
  SubmapManager manager;
  SubmapAssemblyConfig config;
  config.max_keyframes = 10;
  config.max_travel_m = 1.0;
  config.max_dt_sec = 5.0;
  manager.Configure(config);

  manager.OnAcceptedKeyframe(MakeKeyframe(1, 0, 0.0, Eigen::Vector3d::Zero()), false, RuntimeState::kTracking);
  auto result = manager.OnAcceptedKeyframe(MakeKeyframe(2, 0, 1.0, Eigen::Vector3d(2.0, 0.0, 0.0)), false, RuntimeState::kTracking);
  EXPECT_TRUE(result.finalized_submap);
  EXPECT_EQ(result.closing_reason, SubmapClosingReason::kMaxTravel);

  manager.Clear();
  manager.Configure(config);
  manager.OnAcceptedKeyframe(MakeKeyframe(1, 0, 0.0, Eigen::Vector3d::Zero()), false, RuntimeState::kTracking);
  result = manager.OnAcceptedKeyframe(MakeKeyframe(2, 0, 10.0, Eigen::Vector3d(0.1, 0.0, 0.0)), false, RuntimeState::kTracking);
  EXPECT_TRUE(result.finalized_submap);
  EXPECT_EQ(result.closing_reason, SubmapClosingReason::kMaxDt);
}

TEST(SubmapManagerTest, StateBoundaryHasHighestPriority)
{
  SubmapManager manager;
  SubmapAssemblyConfig config;
  config.max_keyframes = 1;
  config.max_travel_m = 0.01;
  config.max_dt_sec = 0.01;
  manager.Configure(config);

  manager.OnAcceptedKeyframe(MakeKeyframe(1, 0, 0.0, Eigen::Vector3d::Zero()), false, RuntimeState::kTracking);
  const auto result = manager.OnAcceptedKeyframe(MakeKeyframe(2, 1, 10.0, Eigen::Vector3d(10.0, 0.0, 0.0), false, RuntimeState::kDegraded),
                                                 true,
                                                 RuntimeState::kTracking);

  EXPECT_TRUE(result.finalized_submap);
  EXPECT_EQ(result.closing_reason, SubmapClosingReason::kStateBoundary);
  ASSERT_EQ(manager.Records().size(), 2U);
  EXPECT_EQ(manager.Records()[0].closing_reason, SubmapClosingReason::kStateBoundary);
  EXPECT_EQ(manager.Records()[0].closing_runtime_state, RuntimeState::kTracking);
  EXPECT_EQ(manager.Records()[1].opening_runtime_state, RuntimeState::kDegraded);
}

TEST(SubmapManagerTest, CommittedFlagRemainsConservative)
{
  SubmapManager manager;
  SubmapAssemblyConfig config;
  manager.Configure(config);

  manager.OnAcceptedKeyframe(MakeKeyframe(1, 0, 0.0, Eigen::Vector3d::Zero(), true), false, RuntimeState::kTracking);
  manager.OnAcceptedKeyframe(MakeKeyframe(2, 0, 1.0, Eigen::Vector3d(0.1, 0.0, 0.0), false), false, RuntimeState::kTracking);

  ASSERT_EQ(manager.Records().size(), 1U);
  EXPECT_FALSE(manager.Records()[0].is_committed);
}
