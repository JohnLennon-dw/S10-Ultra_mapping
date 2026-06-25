#include "fast_livo/submap/scan_context_descriptor.h"

#include <gtest/gtest.h>

namespace
{
PointCloudXYZI MakeEmptyCloud()
{
  return PointCloudXYZI();
}

PointCloudXYZI MakeValidCloud()
{
  PointCloudXYZI cloud;
  for (int ring = 0; ring < 4; ++ring)
  {
    for (int sector = 0; sector < 6; ++sector)
    {
      PointType point;
      point.x = 2.0f + static_cast<float>(ring);
      point.y = 0.5f * static_cast<float>(sector);
      point.z = 0.2f * static_cast<float>(ring + sector);
      point.intensity = 1.0f;
      cloud.push_back(point);
    }
  }
  return cloud;
}
} // namespace

TEST(ScanContextDescriptorTest, EmptyCloudReturnsNotReady)
{
  fast_livo::submap::DescriptorConfig config;
  config.enable_scan_context = true;
  fast_livo::submap::ScanContextDescriptor builder(config);

  const auto result = builder.Build(MakeEmptyCloud());
  EXPECT_FALSE(result.ready);
  EXPECT_EQ(result.descriptor.size(), 0);
}

TEST(ScanContextDescriptorTest, ValidCloudBuildsDescriptorWithExpectedShape)
{
  fast_livo::submap::DescriptorConfig config;
  config.enable_scan_context = true;
  config.ring_num = 12;
  config.sector_num = 18;
  config.max_radius_m = 20.0;
  fast_livo::submap::ScanContextDescriptor builder(config);

  const auto result = builder.Build(MakeValidCloud());
  ASSERT_TRUE(result.ready);
  EXPECT_EQ(result.descriptor.rows(), 12);
  EXPECT_EQ(result.descriptor.cols(), 18);
}

TEST(ScanContextDescriptorTest, RepeatedBuildIsDeterministic)
{
  fast_livo::submap::DescriptorConfig config;
  config.enable_scan_context = true;
  config.ring_num = 10;
  config.sector_num = 16;
  config.max_radius_m = 25.0;
  config.downsample_voxel_m = 0.15;
  fast_livo::submap::ScanContextDescriptor builder(config);

  const auto cloud = MakeValidCloud();
  const auto first = builder.Build(cloud);
  const auto second = builder.Build(cloud);

  ASSERT_TRUE(first.ready);
  ASSERT_TRUE(second.ready);
  EXPECT_TRUE(first.descriptor.isApprox(second.descriptor));
}

TEST(ScanContextDescriptorTest, OutOfRangePointsOnlyReturnNotReady)
{
  fast_livo::submap::DescriptorConfig config;
  config.enable_scan_context = true;
  config.max_radius_m = 5.0;
  fast_livo::submap::ScanContextDescriptor builder(config);

  PointCloudXYZI cloud;
  PointType point;
  point.x = 100.0f;
  point.y = 0.0f;
  point.z = 1.0f;
  point.intensity = 1.0f;
  cloud.push_back(point);

  const auto result = builder.Build(cloud);
  EXPECT_FALSE(result.ready);
  EXPECT_EQ(result.descriptor.size(), 0);
}
