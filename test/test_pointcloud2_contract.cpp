#include "pointcloud2_test_utils.h"

#include "fast_livo/sensor_bridge/ros_input_adapter.h"

#include <gtest/gtest.h>

namespace
{
fast_livo::sensor_bridge::PointCloud2ContractConfig MakeContractConfig()
{
  fast_livo::sensor_bridge::PointCloud2ContractConfig config;
  config.timestamp_field = "timestamp";
  config.row_field = "row_pos";
  config.col_field = "col_pos";
  config.timestamp_scale_to_ms = 1.0e-3;
  config.timestamp_is_relative = false;
  return config;
}
} // namespace

TEST(PointCloud2ContractTest, AcceptsCompleteS10Schema)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(2);
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 2.0F, 3.0F, 10U, 1000.0, 5U, 7U);
  fast_livo::test::PopulateS10Point(msg, 1, 4.0F, 5.0F, 6.0F, 20U, 2000.0, 6U, 8U);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);
  const auto frame = fast_livo::sensor_bridge::BuildLidarFrameFromPointCloud2(
      msg,
      MakeContractConfig(),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);

  EXPECT_TRUE(assessment.valid);
  ASSERT_EQ(frame.points.size(), 2U);
  EXPECT_EQ(frame.points[0].row, 5U);
  EXPECT_EQ(frame.points[0].col, 7U);
  EXPECT_TRUE(frame.points[0].time_is_valid);
  EXPECT_EQ(frame.points[0].point_time_ns, 1000000LL);
  EXPECT_EQ(frame.points[1].row, 6U);
  EXPECT_EQ(frame.points[1].col, 8U);
  EXPECT_EQ(frame.points[1].point_time_ns, 2000000LL);
}

TEST(PointCloud2ContractTest, RejectsMissingTimestampField)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(2, false, true);
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 2.0F, 3.0F, 10U, 0.0, 5U, 7U, false, true);
  fast_livo::test::PopulateS10Point(msg, 1, 4.0F, 5.0F, 6.0F, 20U, 0.0, 6U, 8U, false, true);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);
  const auto summary = fast_livo::sensor_bridge::SummarizePointCloud2Layout(msg, MakeContractConfig());

  EXPECT_FALSE(assessment.layout_valid);
  EXPECT_FALSE(assessment.valid);
  EXPECT_NE(summary.find("timestamp: timestamp [MISS]"), std::string::npos);
}

TEST(PointCloud2ContractTest, FallsBackToOrganizedCoordinatesWhenRowColFieldsMissing)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(3, true, false);
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 0.0F, 0.0F, 10U, 1000.0, 0U, 0U, true, false);
  fast_livo::test::PopulateS10Point(msg, 1, 2.0F, 0.0F, 0.0F, 20U, 2000.0, 0U, 0U, true, false);
  fast_livo::test::PopulateS10Point(msg, 2, 3.0F, 0.0F, 0.0F, 30U, 3000.0, 0U, 0U, true, false);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);
  const auto frame = fast_livo::sensor_bridge::BuildLidarFrameFromPointCloud2(
      msg,
      MakeContractConfig(),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);
  const auto summary = fast_livo::sensor_bridge::SummarizePointCloud2Layout(msg, MakeContractConfig());

  EXPECT_TRUE(assessment.valid);
  ASSERT_EQ(frame.points.size(), 3U);
  EXPECT_EQ(frame.points[0].row, 0U);
  EXPECT_EQ(frame.points[0].col, 0U);
  EXPECT_EQ(frame.points[1].row, 0U);
  EXPECT_EQ(frame.points[1].col, 1U);
  EXPECT_EQ(frame.points[2].row, 0U);
  EXPECT_EQ(frame.points[2].col, 2U);
  EXPECT_NE(summary.find("row: row_pos [MISS]"), std::string::npos);
  EXPECT_NE(summary.find("col: col_pos [MISS]"), std::string::npos);
}

TEST(PointCloud2ContractTest, RejectsUnsupportedTimestampDatatype)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(2, true, true, false, 0U);
  fast_livo::test::PopulateS10Point(msg, 0, 1.0F, 2.0F, 3.0F, 10U, 1000.0, 5U, 7U);
  fast_livo::test::PopulateS10Point(msg, 1, 4.0F, 5.0F, 6.0F, 20U, 2000.0, 6U, 8U);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);
  const auto summary = fast_livo::sensor_bridge::SummarizePointCloud2Layout(msg, MakeContractConfig());

  EXPECT_FALSE(assessment.layout_valid);
  EXPECT_FALSE(assessment.valid);
  EXPECT_NE(summary.find("datatype=UNKNOWN(0)"), std::string::npos);
}

TEST(PointCloud2ContractTest, AcceptsReorderedFieldsWhenNamesAndOffsetsRemainCorrect)
{
  auto msg = fast_livo::test::MakeS10PointCloud2(2, true, true, true);
  fast_livo::test::PopulateS10Point(msg, 0, 7.0F, 8.0F, 9.0F, 42U, 1500.0, 1U, 2U);
  fast_livo::test::PopulateS10Point(msg, 1, 10.0F, 11.0F, 12.0F, 84U, 2500.0, 3U, 4U);

  const auto assessment = fast_livo::sensor_bridge::AssessPointCloud2PointTimes(
      msg,
      MakeContractConfig(),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);
  const auto frame = fast_livo::sensor_bridge::BuildLidarFrameFromPointCloud2(
      msg,
      MakeContractConfig(),
      fast_livo::data_contract::TimestampUnit::kMicroseconds);

  EXPECT_TRUE(assessment.valid);
  ASSERT_EQ(frame.points.size(), 2U);
  EXPECT_FLOAT_EQ(frame.points[0].x, 7.0F);
  EXPECT_FLOAT_EQ(frame.points[0].y, 8.0F);
  EXPECT_FLOAT_EQ(frame.points[0].z, 9.0F);
  EXPECT_EQ(frame.points[0].row, 1U);
  EXPECT_EQ(frame.points[0].col, 2U);
  EXPECT_EQ(frame.points[0].point_time_ns, 1500000LL);
}
