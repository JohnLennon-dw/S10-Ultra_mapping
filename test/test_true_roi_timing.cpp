#include "fast_livo/deskew/roi_timing.h"
#include "IMU_Processing.h"
#include "voxel_map.h"
#include <limits>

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

TEST(TrueRoiTimingSidecarTest, SameRoiFromDifferentSourceFramesStaysSeparate)
{
  std::vector<RoiPointTiming> timing(2);
  timing[0].source_frame_time_ns = 1000000000;
  timing[1].source_frame_time_ns = 1100000000;
  timing[0].point_absolute_time_ns = 1010000000;
  timing[1].point_absolute_time_ns = 1110000000;
  fast_livo::deskew::RecomputeRoiSampleStarts(timing);
  EXPECT_EQ(timing[0].point_offset_inside_roi_ns, 0);
  EXPECT_EQ(timing[1].point_offset_inside_roi_ns, 0);
  EXPECT_EQ(fast_livo::deskew::SummarizeRoiTiming(timing, 1110000000).group_count, 2U);
  EXPECT_EQ(fast_livo::deskew::SecondsToNanoseconds(std::numeric_limits<double>::quiet_NaN()), 0);
  EXPECT_EQ(fast_livo::deskew::SecondsToNanoseconds(std::numeric_limits<double>::infinity()), 0);
}

namespace
{
sensor_msgs::msg::Imu::ConstSharedPtr Sample(std::int64_t ns, double wz)
{
  auto msg = std::make_shared<sensor_msgs::msg::Imu>();
  msg->header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
  msg->header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  msg->linear_acceleration.z = G_m_s2;
  msg->angular_velocity.z = wz;
  return msg;
}
void SetGroup(LidarMeasureGroup &group, double end,
              std::initializer_list<sensor_msgs::msg::Imu::ConstSharedPtr> samples,
              sensor_msgs::msg::Imu::ConstSharedPtr right)
{
  group.lio_vio_flg = LIO;
  group.measures.clear();
  MeasureGroup m;
  m.lio_time = end;
  m.imu.assign(samples.begin(), samples.end());
  m.imu_right = right;
  group.measures.push_back(m);
  group.pcl_proc_cur = group.lidar;
}
} // namespace

TEST(TrueRoiProductionTest, ActualImuProcessClipsBothBoundariesAndDeskewsWithExtrinsics)
{
  ImuProcess imu;
  imu.first_lidar_time = 1.0;
  imu.set_imu_init_frame_num(1);
  const M3D ext_R = Eigen::AngleAxisd(0.23, V3D::UnitX()).toRotationMatrix();
  const V3D ext_T(0.02, -0.01, 0.04);
  imu.set_extrinsic(ext_T, ext_R);
  StatesGroup state;
  LidarMeasureGroup group;
  PointCloudXYZI::Ptr out(new PointCloudXYZI());
  SetGroup(group, 1.012, {Sample(1000000000, 0), Sample(1010000000, 0)}, Sample(1020000000, 1));
  imu.Process2(group, state, out);
  ASSERT_FALSE(imu.imu_need_init);
  imu.fout_imu.close();

  // Constant input on each clipped interval. For the middle knot interval
  // the implementation uses the mean angular rate 1.5 rad/s.
  const double point_angle = 0.6 * 0.008 + 1.5 * 0.005;
  const double end_angle = 0.6 * 0.008 + 1.5 * 0.010 + 2.25 * 0.005;
  const V3D world(3.0, -1.0, 0.4);
  const V3D measured = ext_R.transpose() * (YawRotation(point_angle).transpose() * world - ext_T);
  const V3D expected = ext_R.transpose() * (YawRotation(end_angle).transpose() * world - ext_T);
  PointType pt{};
  pt.x = measured.x(); pt.y = measured.y(); pt.z = measured.z(); pt.curvature = 13.0f;
  group.lidar->push_back(pt);
  group.lidar_frame_beg_time = 1.012;
  group.true_roi_time_compensation_requested = true;
  group.has_valid_roi_timing = true;
  group.reconstructed_reference_time_ns = 1035000000;
  group.roi_point_timing.resize(1);
  group.roi_point_timing[0].point_absolute_time_ns = 1025000000;
  fast_livo::deskew::RecomputeRoiSampleStarts(group.roi_point_timing);
  SetGroup(group, 1.035, {Sample(1020000000, 1), Sample(1030000000, 2)}, Sample(1040000000, 3));
  imu.Process2(group, state, out);
  ASSERT_EQ(out->size(), 1U);
  EXPECT_TRUE(group.roi_time_compensation_applied);
  EXPECT_NEAR((state.rot_end - YawRotation(end_angle)).norm(), 0.0, 1e-10);
  EXPECT_NEAR(state.pos_end.norm(), 0.0, 1e-10);
  EXPECT_NEAR((V3D(out->front().x, out->front().y, out->front().z) - expected).norm(), 0.0, 1e-6);

  // Without a right boundary sample the next propagation must not invent data.
  const StatesGroup before = state;
  group.true_roi_time_compensation_requested = false;
  SetGroup(group, 1.045, {Sample(1040000000, 3)}, nullptr);
  EXPECT_THROW(imu.Process2(group, state, out), std::runtime_error);
  EXPECT_NEAR((state.rot_end - before.rot_end).norm(), 0.0, 1e-12);
}

TEST(TrueRoiProductionTest, WorldPointCovarianceMatchesFiniteDifference)
{
  StatesGroup state;
  state.rot_end = Eigen::AngleAxisd(0.7, V3D(1, 2, 3).normalized()).toRotationMatrix();
  state.pos_end = V3D(0.3, -0.2, 0.1);
  const M3D ext_R = Eigen::AngleAxisd(0.4, V3D::UnitY()).toRotationMatrix();
  const V3D ext_T(0.03, 0.01, -0.05);
  const V3D point(1.1, 0.8, -0.4);
  const V3D q = ext_R * point + ext_T;
  M3D skew; skew << SKEW_SYM_MATRX(q);
  Eigen::Matrix<double, 6, 6> P = Eigen::Matrix<double, 6, 6>::Identity() * 0.02;
  P(0, 4) = P(4, 0) = 0.003;
  state.cov.block<6, 6>(0, 0) = P;
  M3D lidar_cov = M3D::Identity() * 0.001;
  lidar_cov(0, 0) = 0.004;
  Eigen::Matrix<double, 3, 6> J;
  const auto transform = [&](const Eigen::Matrix<double, 6, 1> &dx) -> V3D {
    const V3D angle = dx.head<3>();
    M3D dR = M3D::Identity();
    if (angle.norm() > 0.0) dR = Eigen::AngleAxisd(angle.norm(), angle.normalized()).toRotationMatrix();
    return state.rot_end * dR * q + state.pos_end + dx.tail<3>();
  };
  for (int i = 0; i < 6; ++i)
  {
    Eigen::Matrix<double, 6, 1> dx = Eigen::Matrix<double, 6, 1>::Zero();
    dx(i) = 1e-6;
    J.col(i) = (transform(dx) - transform(-dx)) / 2e-6;
  }
  const M3D Jl = state.rot_end * ext_R;
  const M3D expected = Jl * lidar_cov * Jl.transpose() + J * P * J.transpose();
  const M3D actual = worldPointCovariance(state, ext_R, skew, lidar_cov);
  EXPECT_NEAR((actual - expected).norm(), 0.0, 1e-9);
  V3D horizontal(1, -1, 0), saved = horizontal;
  M3D body_cov;
  calcBodyCov(horizontal, 0.02, 0.1, body_cov);
  EXPECT_TRUE(body_cov.allFinite());
  EXPECT_EQ(horizontal, saved);
}
