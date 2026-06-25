#include "fast_livo/submap/archive_supervisor.h"

#include <gtest/gtest.h>

using fast_livo::runtime::RuntimeState;
using fast_livo::submap::ArchiveConfig;
using fast_livo::submap::ArchiveFrameInput;
using fast_livo::submap::ArchiveSupervisor;

namespace
{
PointCloudXYZI::Ptr MakeCloud(const float x, const float y, const float z)
{
  auto cloud = PointCloudXYZI::Ptr(new PointCloudXYZI());
  PointType point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = 1.0f;
  cloud->push_back(point);
  return cloud;
}

ArchiveFrameInput MakeInput(const double stamp_sec,
                            const std::uint64_t frame_num,
                            const Eigen::Vector3d &translation,
                            const RuntimeState state,
                            const int feature_num = 400,
                            const double residual = 0.03,
                            const bool reliable = true)
{
  ArchiveFrameInput input;
  input.update_time_sec = stamp_sec;
  input.frame_num = frame_num;
  input.T_w_l = Eigen::Matrix4d::Identity();
  input.T_w_l.block<3, 1>(0, 3) = translation;
  input.T_w_i = input.T_w_l;
  input.runtime_snapshot.state = state;
  input.effective_feature_num = feature_num;
  input.average_residual = residual;
  input.measurement_reliable = reliable;
  input.archive_cloud = MakeCloud(static_cast<float>(translation.x()), 0.0f, 0.0f);
  return input;
}
} // namespace

TEST(ArchiveSupervisorTest, DisabledArchiveProducesNoRecords)
{
  ArchiveSupervisor supervisor;
  ArchiveConfig config;
  config.enable = false;
  supervisor.Configure(config);

  supervisor.OnLioFrame(MakeInput(0.0, 0, Eigen::Vector3d::Zero(), RuntimeState::kTracking));
  EXPECT_EQ(supervisor.KeyframeCount(), 0U);
  EXPECT_EQ(supervisor.SubmapCount(), 0U);
}

TEST(ArchiveSupervisorTest, EnabledArchiveBuildsKeyframesAndSubmaps)
{
  ArchiveSupervisor supervisor;
  ArchiveConfig config;
  config.enable = true;
  config.keyframe.min_translation_m = 0.1;
  config.keyframe.max_dt_sec = 10.0;
  config.submap.max_keyframes = 2;
  supervisor.Configure(config);

  supervisor.OnLioFrame(MakeInput(0.0, 0, Eigen::Vector3d::Zero(), RuntimeState::kTracking));
  supervisor.OnLioFrame(MakeInput(0.5, 1, Eigen::Vector3d(0.2, 0.0, 0.0), RuntimeState::kTracking));
  supervisor.OnLioFrame(MakeInput(1.0, 2, Eigen::Vector3d(0.4, 0.0, 0.0), RuntimeState::kTracking));

  EXPECT_EQ(supervisor.KeyframeCount(), 3U);
  EXPECT_EQ(supervisor.SubmapCount(), 2U);
  EXPECT_TRUE(supervisor.Keyframes()[0].is_committed);
  EXPECT_TRUE(supervisor.Keyframes()[0].pointcloud_ready);
  EXPECT_FALSE(supervisor.Keyframes()[0].descriptor_ready);
}

TEST(ArchiveSupervisorTest, DescriptorDisabledKeepsDescriptorNotReady)
{
  ArchiveSupervisor supervisor;
  ArchiveConfig config;
  config.enable = true;
  config.descriptor.enable_scan_context = false;
  supervisor.Configure(config);

  supervisor.OnLioFrame(MakeInput(0.0, 0, Eigen::Vector3d::Zero(), RuntimeState::kTracking));

  ASSERT_EQ(supervisor.KeyframeCount(), 1U);
  EXPECT_FALSE(supervisor.Keyframes()[0].descriptor_ready);
  EXPECT_EQ(supervisor.Status().descriptor_ready_keyframes, 0U);
  EXPECT_EQ(supervisor.Status().descriptor_failed_keyframes, 0U);
}

TEST(ArchiveSupervisorTest, DescriptorEnabledBuildsDescriptorForValidKeyframe)
{
  ArchiveSupervisor supervisor;
  ArchiveConfig config;
  config.enable = true;
  config.descriptor.enable_scan_context = true;
  config.descriptor.ring_num = 8;
  config.descriptor.sector_num = 12;
  config.descriptor.max_radius_m = 15.0;
  supervisor.Configure(config);

  supervisor.OnLioFrame(MakeInput(0.0, 0, Eigen::Vector3d(1.0, 0.5, 0.0), RuntimeState::kTracking));

  ASSERT_EQ(supervisor.KeyframeCount(), 1U);
  ASSERT_TRUE(supervisor.Keyframes()[0].descriptor_ready);
  EXPECT_EQ(supervisor.Keyframes()[0].descriptor.rows(), 8);
  EXPECT_EQ(supervisor.Keyframes()[0].descriptor.cols(), 12);
  EXPECT_EQ(supervisor.Status().descriptor_ready_keyframes, 1U);
  EXPECT_EQ(supervisor.Status().descriptor_failed_keyframes, 0U);
}

TEST(ArchiveSupervisorTest, StateBoundarySplitsSubmapAndAdvancesEpoch)
{
  ArchiveSupervisor supervisor;
  ArchiveConfig config;
  config.enable = true;
  config.keyframe.min_translation_m = 10.0;
  config.keyframe.max_dt_sec = 10.0;
  supervisor.Configure(config);

  supervisor.OnLioFrame(MakeInput(0.0, 0, Eigen::Vector3d::Zero(), RuntimeState::kTracking));
  supervisor.OnLioFrame(MakeInput(0.1, 1, Eigen::Vector3d::Zero(), RuntimeState::kDegraded, 100, 0.2, false));

  ASSERT_EQ(supervisor.KeyframeCount(), 2U);
  ASSERT_EQ(supervisor.SubmapCount(), 2U);
  EXPECT_EQ(supervisor.Keyframes()[0].map_epoch_id, 0U);
  EXPECT_EQ(supervisor.Keyframes()[1].map_epoch_id, 1U);
  EXPECT_TRUE(supervisor.Keyframes()[0].is_committed);
  EXPECT_FALSE(supervisor.Keyframes()[1].is_committed);
  EXPECT_EQ(supervisor.Submaps()[0].closing_reason, fast_livo::submap::SubmapClosingReason::kStateBoundary);
}

TEST(ArchiveSupervisorTest, KeyframeCloudIsDeepCopied)
{
  ArchiveSupervisor supervisor;
  ArchiveConfig config;
  config.enable = true;
  supervisor.Configure(config);

  auto input = MakeInput(0.0, 0, Eigen::Vector3d::Zero(), RuntimeState::kTracking);
  auto mutable_cloud = MakeCloud(0.0f, 0.0f, 0.0f);
  input.archive_cloud = mutable_cloud;
  supervisor.OnLioFrame(input);
  ASSERT_EQ(supervisor.KeyframeCount(), 1U);
  ASSERT_TRUE(supervisor.Keyframes()[0].pointcloud_ready);

  mutable_cloud->points[0].x = 42.0f;
  EXPECT_FLOAT_EQ(supervisor.Keyframes()[0].keyframe_cloud->points[0].x, 0.0f);
}

TEST(ArchiveSupervisorTest, DescriptorUsesArchivedCloudSnapshot)
{
  ArchiveSupervisor supervisor;
  ArchiveConfig config;
  config.enable = true;
  config.descriptor.enable_scan_context = true;
  config.descriptor.ring_num = 6;
  config.descriptor.sector_num = 18;
  config.descriptor.max_radius_m = 20.0;
  supervisor.Configure(config);

  auto input = MakeInput(0.0, 0, Eigen::Vector3d::Zero(), RuntimeState::kTracking);
  auto mutable_cloud = PointCloudXYZI::Ptr(new PointCloudXYZI());
  for (int i = 0; i < 12; ++i)
  {
    PointType point;
    point.x = 1.0f + static_cast<float>(i) * 0.3f;
    point.y = 0.2f * static_cast<float>(i % 3);
    point.z = static_cast<float>(i) * 0.1f;
    point.intensity = 1.0f;
    mutable_cloud->push_back(point);
  }
  input.archive_cloud = mutable_cloud;

  supervisor.OnLioFrame(input);
  ASSERT_EQ(supervisor.KeyframeCount(), 1U);
  ASSERT_TRUE(supervisor.Keyframes()[0].descriptor_ready);
  const auto archived_descriptor = supervisor.Keyframes()[0].descriptor;

  for (auto &point : mutable_cloud->points)
  {
    point.x += 50.0f;
    point.y += 50.0f;
    point.z += 10.0f;
  }

  ASSERT_TRUE(supervisor.Keyframes()[0].descriptor_ready);
  EXPECT_TRUE(supervisor.Keyframes()[0].descriptor.isApprox(archived_descriptor));
}
