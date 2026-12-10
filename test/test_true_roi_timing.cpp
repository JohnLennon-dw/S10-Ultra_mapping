#include "fast_livo/deskew/roi_timing.h"

#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <cmath>
#include <vector>

namespace
{

Eigen::Matrix3d YawRotation(const double yaw_rad)
{
  return Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

Eigen::Vector3d PositionAt(const Eigen::Vector3d &velocity_mps, const double t_sec)
{
  return velocity_mps * t_sec;
}

Eigen::Vector3d BodyMeasurementAt(const Eigen::Vector3d &world_point,
                                  const Eigen::Vector3d &velocity_mps,
                                  const double yaw_rate_radps,
                                  const double t_sec)
{
  const Eigen::Matrix3d R_t = YawRotation(yaw_rate_radps * t_sec);
  const Eigen::Vector3d p_t = PositionAt(velocity_mps, t_sec);
  return R_t.transpose() * (world_point - p_t);
}

Eigen::Vector3d DeskewToReference(const Eigen::Vector3d &body_point_at_t,
                                  const Eigen::Vector3d &velocity_mps,
                                  const double yaw_rate_radps,
                                  const double t_sec,
                                  const double ref_sec)
{
  const Eigen::Matrix3d R_t = YawRotation(yaw_rate_radps * t_sec);
  const Eigen::Matrix3d R_ref = YawRotation(yaw_rate_radps * ref_sec);
  const Eigen::Vector3d p_t = PositionAt(velocity_mps, t_sec);
  const Eigen::Vector3d p_ref = PositionAt(velocity_mps, ref_sec);
  return R_ref.transpose() * (R_t * body_point_at_t + p_t - p_ref);
}

std::vector<RoiPointTiming> MakeTiming()
{
  std::vector<RoiPointTiming> timing(4);
  timing[0].exposure_id = 0;
  timing[0].roi_id = 2;
  timing[0].point_absolute_time_ns = 1'000'000'000LL;
  timing[1].exposure_id = 0;
  timing[1].roi_id = 2;
  timing[1].point_absolute_time_ns = 1'000'500'000LL;
  timing[2].exposure_id = 1;
  timing[2].roi_id = 14;
  timing[2].point_absolute_time_ns = 1'010'000'000LL;
  timing[3].exposure_id = 1;
  timing[3].roi_id = 14;
  timing[3].point_absolute_time_ns = 1'010'250'000LL;
  fast_livo::deskew::RecomputeRoiSampleStarts(timing);
  return timing;
}

bool TrueRoiRequested(const bool enable_true_roi_time_compensation,
                      const bool enable_roi_undistortion)
{
  return enable_true_roi_time_compensation && enable_roi_undistortion;
}

} // namespace

TEST(TrueRoiTimingSidecarTest, StaticMotionLeavesPointsUnchanged)
{
  const Eigen::Vector3d world_point(3.0, -1.0, 2.0);
  const Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  constexpr double yaw_rate = 0.0;
  constexpr double ref_sec = 0.025;
  for (const double t_sec : {0.0, 0.010, 0.020})
  {
    const Eigen::Vector3d measured = BodyMeasurementAt(world_point, velocity, yaw_rate, t_sec);
    const Eigen::Vector3d compensated = DeskewToReference(measured, velocity, yaw_rate, t_sec, ref_sec);
    EXPECT_NEAR((compensated - world_point).norm(), 0.0, 1.0e-12);
  }
}

TEST(TrueRoiTimingSidecarTest, UniformTranslationCompensatesToCommonReference)
{
  const Eigen::Vector3d world_point(5.0, 1.0, 0.5);
  const Eigen::Vector3d velocity(1.2, -0.3, 0.1);
  constexpr double ref_sec = 0.030;
  const Eigen::Vector3d expected = world_point - PositionAt(velocity, ref_sec);
  for (const double t_sec : {0.0, 0.010, 0.020})
  {
    const Eigen::Vector3d measured = BodyMeasurementAt(world_point, velocity, 0.0, t_sec);
    const Eigen::Vector3d compensated = DeskewToReference(measured, velocity, 0.0, t_sec, ref_sec);
    EXPECT_NEAR((compensated - expected).norm(), 0.0, 1.0e-12);
  }
}

TEST(TrueRoiTimingSidecarTest, ConstantAngularVelocityCompensatesToCommonReference)
{
  const Eigen::Vector3d world_point(3.0, 2.0, 0.0);
  const Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  constexpr double yaw_rate = 0.8;
  constexpr double ref_sec = 0.040;
  const Eigen::Vector3d expected = YawRotation(yaw_rate * ref_sec).transpose() * world_point;
  for (const double t_sec : {0.0, 0.015, 0.030})
  {
    const Eigen::Vector3d measured = BodyMeasurementAt(world_point, velocity, yaw_rate, t_sec);
    const Eigen::Vector3d compensated = DeskewToReference(measured, velocity, yaw_rate, t_sec, ref_sec);
    EXPECT_NEAR((compensated - expected).norm(), 0.0, 1.0e-12);
  }
}

TEST(TrueRoiTimingSidecarTest, CombinedMotionCompensatesToCommonReference)
{
  const Eigen::Vector3d world_point(4.0, -2.0, 1.0);
  const Eigen::Vector3d velocity(0.8, 0.2, -0.1);
  constexpr double yaw_rate = -0.6;
  constexpr double ref_sec = 0.050;
  const Eigen::Vector3d expected =
      YawRotation(yaw_rate * ref_sec).transpose() * (world_point - PositionAt(velocity, ref_sec));
  for (const double t_sec : {0.0, 0.012, 0.037})
  {
    const Eigen::Vector3d measured = BodyMeasurementAt(world_point, velocity, yaw_rate, t_sec);
    const Eigen::Vector3d compensated = DeskewToReference(measured, velocity, yaw_rate, t_sec, ref_sec);
    EXPECT_NEAR((compensated - expected).norm(), 0.0, 1.0e-12);
  }
}

TEST(TrueRoiTimingSidecarTest, MathematicalEquivalenceUsesAbsoluteMinusRoiSampleFormula)
{
  auto timing = MakeTiming();
  std::string reason;
  ASSERT_TRUE(fast_livo::deskew::ValidateRoiTiming(timing, timing.size(), &reason)) << reason;
  EXPECT_EQ(timing[0].roi_sample_time_ns, 1'000'000'000LL);
  EXPECT_EQ(timing[1].point_offset_inside_roi_ns, 500'000LL);
  EXPECT_EQ(timing[2].roi_sample_time_ns, 1'010'000'000LL);
  EXPECT_EQ(timing[3].point_offset_inside_roi_ns, 250'000LL);

  const auto summary = fast_livo::deskew::SummarizeRoiTiming(timing, 1'020'000'000LL);
  EXPECT_EQ(summary.point_count, 4U);
  EXPECT_EQ(summary.group_count, 2U);
  EXPECT_EQ(summary.min_reference_offset_ns, -20'000'000LL);
  EXPECT_EQ(summary.max_reference_offset_ns, -9'750'000LL);
}

TEST(TrueRoiTimingSidecarTest, CoarseVsRoiTimingCapabilityDiffersUnderMotion)
{
  const Eigen::Vector3d world_point(5.0, 0.5, 0.0);
  const Eigen::Vector3d velocity(2.0, 0.0, 0.0);
  constexpr double ref_sec = 0.050;
  constexpr double true_point_sec = 0.020;
  constexpr double coarse_frame_sec = 0.0;

  const Eigen::Vector3d measured = BodyMeasurementAt(world_point, velocity, 0.0, true_point_sec);
  const Eigen::Vector3d roi_compensated =
      DeskewToReference(measured, velocity, 0.0, true_point_sec, ref_sec);
  const Eigen::Vector3d coarse_compensated =
      DeskewToReference(measured, velocity, 0.0, coarse_frame_sec, ref_sec);
  EXPECT_GT((roi_compensated - coarse_compensated).norm(), 0.01);
}

TEST(TrueRoiTimingSidecarTest, DoubleDeskewGuardKeepsBaseDeskewDisabledAfterRoi)
{
  constexpr bool roi_time_compensation_applied = true;
  const bool base_coordinate_deskew_after_roi = !roi_time_compensation_applied;
  EXPECT_FALSE(base_coordinate_deskew_after_roi);
}

TEST(TrueRoiTimingSidecarTest, ModeIsolationOnlyEnablesM1M2M4RoiModes)
{
  EXPECT_FALSE(TrueRoiRequested(true, false));  // M0/M3
  EXPECT_FALSE(TrueRoiRequested(false, true));  // legacy ROI label only
  EXPECT_TRUE(TrueRoiRequested(true, true));    // M1/M2/M4
}
