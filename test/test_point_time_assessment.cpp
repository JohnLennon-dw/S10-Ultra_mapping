#include "pointcloud2_test_utils.h"

#include "fast_livo/sensor_bridge/ros_input_adapter.h"

#include <gtest/gtest.h>

#include <limits>

namespace
{
fast_livo::sensor_bridge::PointCloud2ContractConfig MakeContractConfig(const bool timestamp_is_relative = false)
{
  fast_livo::sensor_bridge::PointCloud2ContractConfig config;
  config.timestamp_field = "timestamp";
  config.timestamp_scale_to_ms = 1.0e-3;
  config.timestamp_is_relative = timestamp_is_relative;
  config.point_filter_num = 1;
  config.blind_range_squared = 0.0;
  return config;
}
} // namespace

TEST(PointTimeAssessmentTest, AcceptsMonotonicAbsoluteTimestamps)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(3);
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 0.0F, 0.0F, 10U, 1000000.0, 0U, 0U);
  fast_livo::test::PopulateS10Point(msg, 1, 2.0F, 0.0F, 0.0F, 20U, 1001000.0, 0U, 1U);
  fast_livo::test::PopulateS10Point(msg, 2, 3.0F, 0.0F, 0.0F, 30U, 1002000.0, 0U, 2U);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(false),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);

  EXPECT_TRUE(assessment.layout_valid);
  EXPECT_TRUE(assessment.valid);
  EXPECT_TRUE(assessment.monotonic);
  EXPECT_FALSE(assessment.point_time_is_relative);
  EXPECT_TRUE(assessment.used_absolute);
  EXPECT_EQ(assessment.accepted_point_count, 3U);
  EXPECT_EQ(assessment.invalid_point_count, 0U);
  EXPECT_DOUBLE_EQ(assessment.raw_min, 1000000.0);
  EXPECT_DOUBLE_EQ(assessment.raw_max, 1002000.0);
  EXPECT_DOUBLE_EQ(assessment.observed_span_ms, 2.0);
}

TEST(PointTimeAssessmentTest, AcceptsMonotonicRelativeTimestamps)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(3);
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 1.0F, 0.0F, 10U, 0.0, 0U, 0U);
  fast_livo::test::PopulateS10Point(msg, 1, 2.0F, 1.0F, 0.0F, 20U, 500.0, 0U, 1U);
  fast_livo::test::PopulateS10Point(msg, 2, 3.0F, 1.0F, 0.0F, 30U, 1500.0, 0U, 2U);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(true),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);

  EXPECT_TRUE(assessment.layout_valid);
  EXPECT_TRUE(assessment.valid);
  EXPECT_TRUE(assessment.monotonic);
  EXPECT_TRUE(assessment.point_time_is_relative);
  EXPECT_FALSE(assessment.used_absolute);
  EXPECT_DOUBLE_EQ(assessment.raw_min, 0.0);
  EXPECT_DOUBLE_EQ(assessment.raw_max, 1500.0);
  EXPECT_DOUBLE_EQ(assessment.observed_span_ms, 1.5);
}

TEST(PointTimeAssessmentTest, FlagsNonMonotonicButFiniteTimestamps)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(3);
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 0.0F, 1.0F, 10U, 1000.0, 0U, 0U);
  fast_livo::test::PopulateS10Point(msg, 1, 2.0F, 0.0F, 1.0F, 20U, 3000.0, 0U, 1U);
  fast_livo::test::PopulateS10Point(msg, 2, 3.0F, 0.0F, 1.0F, 30U, 2000.0, 0U, 2U);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(false),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);

  EXPECT_TRUE(assessment.layout_valid);
  EXPECT_TRUE(assessment.valid);
  EXPECT_FALSE(assessment.monotonic);
  EXPECT_EQ(assessment.out_of_order_count, 1U);
  EXPECT_EQ(assessment.invalid_point_count, 0U);
  EXPECT_DOUBLE_EQ(assessment.raw_min, 1000.0);
  EXPECT_DOUBLE_EQ(assessment.raw_max, 3000.0);
  EXPECT_DOUBLE_EQ(assessment.observed_span_ms, 2.0);
}

TEST(PointTimeAssessmentTest, CountsInvalidTimestampsWithoutRejectingValidPoints)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(3);
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 2.0F, 0.0F, 10U, 1000.0, 0U, 0U);
  fast_livo::test::PopulateS10Point(msg,
                                    1,
                                    2.0F,
                                    2.0F,
                                    0.0F,
                                    20U,
                                    std::numeric_limits<double>::quiet_NaN(),
                                    0U,
                                    1U);
  fast_livo::test::PopulateS10Point(msg, 2, 3.0F, 2.0F, 0.0F, 30U, 3000.0, 0U, 2U);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(false),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);

  EXPECT_TRUE(assessment.layout_valid);
  EXPECT_TRUE(assessment.valid);
  EXPECT_TRUE(assessment.has_invalid);
  EXPECT_EQ(assessment.accepted_point_count, 2U);
  EXPECT_EQ(assessment.invalid_point_count, 1U);
  EXPECT_DOUBLE_EQ(assessment.raw_min, 1000.0);
  EXPECT_DOUBLE_EQ(assessment.raw_max, 3000.0);
}

TEST(PointTimeAssessmentTest, RejectsFrameWhenAllTimestampsAreInvalid)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(3);
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 3.0F, 0.0F, 10U, nan, 0U, 0U);
  fast_livo::test::PopulateS10Point(msg, 1, 2.0F, 3.0F, 0.0F, 20U, nan, 0U, 1U);
  fast_livo::test::PopulateS10Point(msg, 2, 3.0F, 3.0F, 0.0F, 30U, nan, 0U, 2U);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(false),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);

  EXPECT_TRUE(assessment.layout_valid);
  EXPECT_FALSE(assessment.valid);
  EXPECT_TRUE(assessment.has_invalid);
  EXPECT_EQ(assessment.accepted_point_count, 0U);
  EXPECT_EQ(assessment.invalid_point_count, 3U);
  EXPECT_DOUBLE_EQ(assessment.observed_span_ms, 0.0);
}
