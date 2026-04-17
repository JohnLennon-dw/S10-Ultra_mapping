#include "fast_livo/runtime/sync_decision.h"

#include <gtest/gtest.h>

using fast_livo::runtime::EvaluateLivoSyncDecision;
using fast_livo::runtime::EvaluateOnlyLioSyncReadiness;
using fast_livo::runtime::LivoSyncInputs;
using fast_livo::runtime::OnlyLioSyncInputs;
using fast_livo::runtime::SyncReadiness;

TEST(SyncDecisionTest, OnlyLioWaitsForImuCoverage)
{
  OnlyLioSyncInputs inputs;
  inputs.imu_enabled = true;
  inputs.has_imu_data = true;
  inputs.lidar_frame_end_time = 10.0;
  inputs.newest_imu_time = 9.99;

  EXPECT_EQ(EvaluateOnlyLioSyncReadiness(inputs), SyncReadiness::kWaitForImu);
}

TEST(SyncDecisionTest, OnlyLioAcceptsExactCoverageBoundary)
{
  OnlyLioSyncInputs inputs;
  inputs.imu_enabled = true;
  inputs.has_imu_data = true;
  inputs.lidar_frame_end_time = 10.0;
  inputs.newest_imu_time = 10.0;

  EXPECT_EQ(EvaluateOnlyLioSyncReadiness(inputs), SyncReadiness::kReady);
}

TEST(SyncDecisionTest, LivoWaitsForImageWhenNewestLidarDoesNotReachCaptureTime)
{
  LivoSyncInputs inputs;
  inputs.has_lidar_data = true;
  inputs.has_image_data = true;
  inputs.has_imu_data = true;
  inputs.image_capture_time = 5.0;
  inputs.newest_lidar_time = 4.9;
  inputs.newest_imu_time = 5.1;

  const auto decision = EvaluateLivoSyncDecision(inputs);

  EXPECT_EQ(decision.readiness, SyncReadiness::kWaitForImage);
  EXPECT_FALSE(decision.clamp_minor_lag);
}

TEST(SyncDecisionTest, LivoWaitsForImuWhenImageTimeExceedsNewestImu)
{
  LivoSyncInputs inputs;
  inputs.has_lidar_data = true;
  inputs.has_image_data = true;
  inputs.has_imu_data = true;
  inputs.image_capture_time = 5.0;
  inputs.newest_lidar_time = 5.1;
  inputs.newest_imu_time = 4.95;

  const auto decision = EvaluateLivoSyncDecision(inputs);

  EXPECT_EQ(decision.readiness, SyncReadiness::kWaitForImu);
}

TEST(SyncDecisionTest, LivoDropsStaleImageWhenLagExceedsSlack)
{
  LivoSyncInputs inputs;
  inputs.has_lidar_data = true;
  inputs.has_image_data = true;
  inputs.has_imu_data = true;
  inputs.image_sync_slack = 0.02;
  inputs.last_lio_update_time = 10.0;
  inputs.image_capture_time = 9.8;
  inputs.newest_lidar_time = 10.2;
  inputs.newest_imu_time = 10.2;

  const auto decision = EvaluateLivoSyncDecision(inputs);

  EXPECT_EQ(decision.readiness, SyncReadiness::kDropStaleImage);
  EXPECT_GT(decision.stale_lag, inputs.image_sync_slack);
}

TEST(SyncDecisionTest, LivoClampsMinorLagAndTreatsEqualCoverageAsReady)
{
  LivoSyncInputs inputs;
  inputs.has_lidar_data = true;
  inputs.has_image_data = true;
  inputs.has_imu_data = true;
  inputs.image_sync_slack = 0.05;
  inputs.last_lio_update_time = 10.0;
  inputs.image_capture_time = 9.99998;
  inputs.newest_lidar_time = 10.0;
  inputs.newest_imu_time = 10.0;

  const auto decision = EvaluateLivoSyncDecision(inputs);

  EXPECT_EQ(decision.readiness, SyncReadiness::kReady);
  EXPECT_TRUE(decision.clamp_minor_lag);
  EXPECT_DOUBLE_EQ(decision.adjusted_image_capture_time, 10.0);
}
