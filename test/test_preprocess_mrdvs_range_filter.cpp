#include "pointcloud2_test_utils.h"

#include "preprocess.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{

void ConfigureMrdvsPreprocess(Preprocess &preprocess,
                              const DualExposureInputMode mode,
                              const double near_far_threshold_m = 6.0,
                              const std::size_t min_low_points = 0,
                              const std::size_t min_high_points = 0)
{
  preprocess.max_range = 0.0;
  preprocess.set(false, 100, 0.01, 1);
  preprocess.configurePointCloud2Layout("x",
                                        "y",
                                        "z",
                                        "intensity",
                                        "timestamp",
                                        "roi_index",
                                        "row_pos",
                                        "col_pos",
                                        "exposure_id",
                                        fast_livo::data_contract::TimestampUnit::kMicroseconds,
                                        1.0e-3,
                                        false,
                                        PointTimeSortMode::kAlways,
                                        PointTimeNormalizationMode::kOff,
                                        0.0);
  DualExposureProcessorConfig dual_config;
  dual_config.mode = mode;
  dual_config.near_far_threshold_m = near_far_threshold_m;
  dual_config.low_exposure_id = 0;
  dual_config.high_exposure_id = 1;
  dual_config.min_low_points = min_low_points;
  dual_config.min_high_points = min_high_points;
  preprocess.configureDualExposureProcessor(dual_config);
}


void ConfigureMrdvsTimingPreprocess(Preprocess &preprocess,
                                    const PointTimeNormalizationMode normalization_mode,
                                    const bool include_exposure_field = false,
                                    const double frame_duration_sec = 0.1)
{
  preprocess.max_range = 0.0;
  preprocess.set(false, 100, 0.01, 1);
  preprocess.configurePointCloud2Layout("x",
                                        "y",
                                        "z",
                                        "intensity",
                                        "timestamp",
                                        "roi_index",
                                        "row_pos",
                                        "col_pos",
                                        include_exposure_field ? "exposure_id" : "",
                                        fast_livo::data_contract::TimestampUnit::kMicroseconds,
                                        1.0e-3,
                                        false,
                                        PointTimeSortMode::kAlways,
                                        normalization_mode,
                                        frame_duration_sec);
  DualExposureProcessorConfig dual_config;
  dual_config.mode = DualExposureInputMode::kDirectConcat;
  dual_config.low_exposure_id = 0;
  dual_config.high_exposure_id = 1;
  preprocess.configureDualExposureProcessor(dual_config);
}

sensor_msgs::msg::PointCloud2 MakeS10TimingCloud(const std::vector<double> &timestamps_us,
                                                 const bool include_exposure_field,
                                                 const std::vector<std::uint8_t> &exposure_ids = {})
{
  auto msg = fast_livo::test::MakeS10PointCloud2(timestamps_us.size(),
                                                 true,
                                                 true,
                                                 false,
                                                 sensor_msgs::msg::PointField::FLOAT64,
                                                 true,
                                                 include_exposure_field);
  for (std::size_t i = 0; i < timestamps_us.size(); ++i)
  {
    const std::uint8_t roi = static_cast<std::uint8_t>(i % 12U);
    const std::uint8_t exposure =
        i < exposure_ids.size() ? exposure_ids[i] : static_cast<std::uint8_t>(i >= 12U ? 1U : 0U);
    fast_livo::test::PopulateS10Point(msg,
                                      i,
                                      2.0F + static_cast<float>(0.01 * static_cast<double>(i)),
                                      0.0F,
                                      0.0F,
                                      static_cast<std::uint32_t>(10U + i),
                                      timestamps_us[i],
                                      0U,
                                      static_cast<std::uint16_t>(i));
    fast_livo::test::PopulateS10RoiAndExposure(msg, i, roi, exposure);
  }
  return msg;
}

std::pair<float, float> CurvatureMinMax(const PointCloudXYZI &cloud)
{
  float min_value = std::numeric_limits<float>::infinity();
  float max_value = -std::numeric_limits<float>::infinity();
  for (const auto &point : cloud.points)
  {
    min_value = std::min(min_value, point.curvature);
    max_value = std::max(max_value, point.curvature);
  }
  return {min_value, max_value};
}

sensor_msgs::msg::PointCloud2 MakeExposureModeTestCloud()
{
  auto msg = fast_livo::test::MakeS10PointCloud2(
      5,
      true,
      true,
      false,
      sensor_msgs::msg::PointField::FLOAT64,
      true,
      true);
  for (std::size_t i = 0; i < 5; ++i)
  {
    fast_livo::test::PopulateS10Point(msg,
                                      i,
                                      static_cast<float>(1.0 + static_cast<double>(i)),
                                      0.0F,
                                      0.0F,
                                      static_cast<std::uint32_t>(10U + i),
                                      1000.0 + static_cast<double>(i),
                                      0U,
                                      static_cast<std::uint16_t>(i));
  }
  fast_livo::test::PopulateS10RoiAndExposure(msg, 0, 0U, 0U);
  fast_livo::test::PopulateS10RoiAndExposure(msg, 1, 1U, 0U);
  fast_livo::test::PopulateS10RoiAndExposure(msg, 2, 12U, 1U);
  fast_livo::test::PopulateS10RoiAndExposure(msg, 3, 13U, 1U);
  fast_livo::test::PopulateS10RoiAndExposure(msg, 4, 2U, 0U);
  return msg;
}

sensor_msgs::msg::PointCloud2 MakeStageBNearFarTestCloud()
{
  auto msg = fast_livo::test::MakeS10PointCloud2(
      6,
      true,
      true,
      false,
      sensor_msgs::msg::PointField::FLOAT64,
      true,
      true);
  const struct
  {
    float range_m;
    std::uint8_t roi;
    std::uint8_t exposure_id;
  } points[] = {
      {2.0F, 0U, 0U},
      {5.5F, 1U, 0U},
      {8.0F, 2U, 0U},
      {3.0F, 15U, 1U},
      {7.0F, 16U, 1U},
      {12.0F, 17U, 1U},
  };
  for (std::size_t i = 0; i < 6; ++i)
  {
    fast_livo::test::PopulateS10Point(msg,
                                      i,
                                      points[i].range_m,
                                      0.0F,
                                      0.0F,
                                      static_cast<std::uint32_t>(10U + i),
                                      1000.0 + static_cast<double>(i),
                                      0U,
                                      static_cast<std::uint16_t>(i));
    fast_livo::test::PopulateS10RoiAndExposure(msg, i, points[i].roi, points[i].exposure_id);
  }
  return msg;
}

} // namespace


TEST(PreprocessMrdvsDualExposureTimingTest, SingleExposureTwelveRoiSpanIsNotStretchedToFullFrame)
{
  Preprocess preprocess;
  ConfigureMrdvsTimingPreprocess(preprocess, PointTimeNormalizationMode::kDualExposure50ms, false, 0.1);
  std::vector<double> timestamps_us;
  for (std::size_t i = 0; i < 12; ++i)
  {
    timestamps_us.push_back(1000000.0 + 42130.0 * static_cast<double>(i) / 11.0);
  }
  auto msg = MakeS10TimingCloud(timestamps_us, false);

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 12U);
  const auto [min_curvature, max_curvature] = CurvatureMinMax(*pcl_out);
  EXPECT_NEAR(min_curvature, 0.0F, 1.0e-4F);
  EXPECT_NEAR(max_curvature, 42.13F, 0.05F);
  EXPECT_NEAR(preprocess.last_point_time_summary.effective_span_ms, 42.13, 0.05);
  EXPECT_FALSE(preprocess.last_point_time_summary.normalization_applied);
  EXPECT_LT(preprocess.last_point_time_summary.effective_span_ms, 50.0);
}

TEST(PreprocessMrdvsDualExposureTimingTest, DualExposureTimestampGroupsKeepHardwareGap)
{
  Preprocess preprocess;
  ConfigureMrdvsTimingPreprocess(preprocess, PointTimeNormalizationMode::kDualExposure50ms, false, 0.1);
  std::vector<double> timestamps_us;
  for (std::size_t i = 0; i < 12; ++i)
  {
    timestamps_us.push_back(2000000.0 + 42000.0 * static_cast<double>(i) / 11.0);
  }
  for (std::size_t i = 0; i < 12; ++i)
  {
    timestamps_us.push_back(2050000.0 + 42000.0 * static_cast<double>(i) / 11.0);
  }
  auto msg = MakeS10TimingCloud(timestamps_us, false);

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 24U);
  EXPECT_NEAR(pcl_out->points.front().curvature, 0.0F, 1.0e-4F);
  EXPECT_NEAR(pcl_out->points[11].curvature, 42.0F, 0.05F);
  EXPECT_NEAR(pcl_out->points[12].curvature, 50.0F, 0.05F);
  EXPECT_NEAR(pcl_out->points.back().curvature, 92.0F, 0.05F);
  EXPECT_NEAR(preprocess.last_point_time_summary.effective_span_ms, 92.0, 0.05);
  EXPECT_FALSE(preprocess.last_point_time_summary.normalization_applied);
}

TEST(PreprocessMrdvsDualExposureTimingTest, TailGroupsDoNotCreateNegativeOrUnsortedTimes)
{
  Preprocess preprocess;
  ConfigureMrdvsTimingPreprocess(preprocess, PointTimeNormalizationMode::kDualExposure50ms, false, 0.1);
  std::vector<double> timestamps_us;
  for (std::size_t i = 0; i < 12; ++i)
  {
    timestamps_us.push_back(3000000.0 + 42000.0 * static_cast<double>(i) / 11.0);
  }
  timestamps_us.push_back(3050000.0);
  timestamps_us.push_back(3057000.0);
  auto msg = MakeS10TimingCloud(timestamps_us, false);

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 14U);
  float previous = -1.0F;
  for (const auto &point : pcl_out->points)
  {
    EXPECT_GE(point.curvature, 0.0F);
    EXPECT_GE(point.curvature + 1.0e-4F, previous);
    previous = point.curvature;
  }
  EXPECT_NEAR(pcl_out->points[12].curvature, 50.0F, 0.05F);
  EXPECT_NEAR(pcl_out->points.back().curvature, 57.0F, 0.05F);
  EXPECT_NEAR(preprocess.last_point_time_summary.effective_span_ms, 57.0, 0.05);
}

TEST(PreprocessMrdvsDualExposureTimingTest, ExplicitExposureIdTakesPriorityOverTimestampGrouping)
{
  Preprocess preprocess;
  ConfigureMrdvsTimingPreprocess(preprocess, PointTimeNormalizationMode::kDualExposure50ms, true, 0.1);
  std::vector<double> timestamps_us;
  std::vector<std::uint8_t> exposure_ids;
  for (std::size_t i = 0; i < 12; ++i)
  {
    timestamps_us.push_back(4000000.0 + 42000.0 * static_cast<double>(i) / 11.0);
    exposure_ids.push_back(0U);
  }
  for (std::size_t i = 0; i < 12; ++i)
  {
    // Deliberately no 50ms raw timestamp gap: explicit exposure_id must still place
    // these points on the high-exposure 50ms time base.
    timestamps_us.push_back(4004300.0 + 42000.0 * static_cast<double>(i) / 11.0);
    exposure_ids.push_back(1U);
  }
  auto msg = MakeS10TimingCloud(timestamps_us, true, exposure_ids);

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 24U);
  EXPECT_NEAR(pcl_out->points[11].curvature, 42.0F, 0.05F);
  EXPECT_NEAR(pcl_out->points[12].curvature, 50.0F, 0.05F);
  EXPECT_NEAR(pcl_out->points.back().curvature, 92.0F, 0.05F);
  EXPECT_NEAR(preprocess.last_point_time_summary.effective_span_ms, 92.0, 0.05);
}

TEST(DualExposureProcessorTest, ParsesStageBModeName)
{
  bool recognized = false;
  EXPECT_EQ(fast_livo::dual_exposure::ParseInputMode("near_far_once_fusion_no_comp", &recognized),
            DualExposureInputMode::kNearFarOnceFusionNoComp);
  EXPECT_TRUE(recognized);
  EXPECT_EQ(fast_livo::dual_exposure::ParseInputMode("roi_comp_once_fusion", &recognized),
            DualExposureInputMode::kRoiCompOnceFusion);
  EXPECT_TRUE(recognized);
  EXPECT_EQ(fast_livo::dual_exposure::ParseInputMode("dual_exposure_low_dominant", &recognized),
            DualExposureInputMode::kDualExposureLowDominant);
  EXPECT_TRUE(recognized);
  EXPECT_EQ(fast_livo::dual_exposure::ParseInputMode("low_primary_high_optional", &recognized),
            DualExposureInputMode::kDualExposureLowDominant);
  EXPECT_TRUE(recognized);
  EXPECT_EQ(fast_livo::dual_exposure::ParseInputMode("low_dominant_map_supplement", &recognized),
            DualExposureInputMode::kDualExposureLowDominant);
  EXPECT_TRUE(recognized);
  EXPECT_STREQ(fast_livo::dual_exposure::ToString(DualExposureInputMode::kDualExposureLowDominant),
               "dual_exposure_low_dominant");
}

TEST(PreprocessMrdvsRangeFilterTest, DropsPointsBeyondConfiguredMaxRange)
{
  Preprocess preprocess;
  preprocess.max_range = 8.0;
  preprocess.set(false, 100, 0.5, 1);
  preprocess.configurePointCloud2Layout("x",
                                        "y",
                                        "z",
                                        "intensity",
                                        "timestamp",
                                        "roi_index",
                                        "row_pos",
                                        "col_pos",
                                        "exposure_id",
                                        fast_livo::data_contract::TimestampUnit::kMicroseconds,
                                        1.0e-3,
                                        false,
                                        PointTimeSortMode::kAuto,
                                        PointTimeNormalizationMode::kOff,
                                        0.0);

  auto msg = fast_livo::test::MakeS10PointCloud2(4);
  fast_livo::test::PopulateS10Point(msg, 0, 7.0F, 0.0F, 0.0F, 10U, 1000.0, 0U, 0U);
  fast_livo::test::PopulateS10Point(msg, 1, 8.0F, 0.0F, 0.0F, 20U, 2000.0, 0U, 1U);
  fast_livo::test::PopulateS10Point(msg, 2, 8.5F, 0.0F, 0.0F, 30U, 3000.0, 0U, 2U);
  fast_livo::test::PopulateS10Point(msg, 3, 0.1F, 0.0F, 0.0F, 40U, 4000.0, 0U, 3U);

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 2U);
  EXPECT_FLOAT_EQ(pcl_out->points[0].x, 7.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[1].x, 8.0F);
}

TEST(PreprocessMrdvsRangeFilterTest, RealObservedApproxKeepsTailFarCandidateOnly)
{
  Preprocess preprocess;
  preprocess.max_range = 8.0;
  preprocess.set(false, 100, 0.5, 1);
  preprocess.configurePointCloud2Layout("x",
                                        "y",
                                        "z",
                                        "intensity",
                                        "timestamp",
                                        "roi_index",
                                        "row_pos",
                                        "col_pos",
                                        "exposure_id",
                                        fast_livo::data_contract::TimestampUnit::kMicroseconds,
                                        1.0e-3,
                                        false,
                                        PointTimeSortMode::kAlways,
                                        PointTimeNormalizationMode::kOff,
                                        0.0);
  DualExposureProcessorConfig dual_config;
  dual_config.mode = DualExposureInputMode::kRealObservedApprox;
  dual_config.legacy_main_group_count = 12;
  dual_config.legacy_range_threshold_m = 8.0;
  preprocess.configureDualExposureProcessor(dual_config);

  auto msg = fast_livo::test::MakeS10PointCloud2(14);
  for (std::size_t i = 0; i < 12; ++i)
  {
    fast_livo::test::PopulateS10Point(msg,
                                      i,
                                      i == 1 ? 8.5F : 7.0F,
                                      0.0F,
                                      0.0F,
                                      static_cast<std::uint32_t>(10U + i),
                                      1000.0 + static_cast<double>(i),
                                      0U,
                                      static_cast<std::uint16_t>(i));
  }
  fast_livo::test::PopulateS10Point(msg, 12, 8.5F, 0.0F, 0.0F, 30U, 2000.0, 0U, 12U);
  fast_livo::test::PopulateS10Point(msg, 13, 7.0F, 0.0F, 0.0F, 40U, 2001.0, 0U, 13U);

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 12U);
  EXPECT_EQ(preprocess.last_dual_input_timestamp_group_count, 14U);
  EXPECT_EQ(preprocess.last_dual_input_main_near_count, 11U);
  EXPECT_EQ(preprocess.last_dual_input_tail_far_count, 1U);
  EXPECT_EQ(preprocess.last_dual_input_removed_count, 2U);
  EXPECT_FLOAT_EQ(pcl_out->points.back().x, 8.5F);
}

TEST(PreprocessDualExposureModeTest, DirectConcatKeepsLowAndHighInOriginalSelection)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kDirectConcat);
  auto msg = MakeExposureModeTestCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 5U);
  EXPECT_EQ(preprocess.last_dual_input_low_count, 3U);
  EXPECT_EQ(preprocess.last_dual_input_high_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 3U);
  EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_removed_count, 0U);
}

TEST(PreprocessDualExposureModeTest, MissingExposureFieldCountsAsUnknown)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kDirectConcat);
  auto msg = fast_livo::test::MakeS10PointCloud2(
      2,
      true,
      true,
      false,
      sensor_msgs::msg::PointField::FLOAT64,
      true,
      false);
  fast_livo::test::PopulateS10Point(msg, 0, 2.0F, 0.0F, 0.0F, 10U, 1000.0, 0U, 0U);
  fast_livo::test::PopulateS10Point(msg, 1, 7.0F, 0.0F, 0.0F, 20U, 1001.0, 0U, 1U);
  fast_livo::test::PopulateS10RoiAndExposure(msg, 0, 0U, 0U);
  fast_livo::test::PopulateS10RoiAndExposure(msg, 1, 12U, 1U);

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 2U);
  EXPECT_EQ(preprocess.last_dual_input_low_count, 0U);
  EXPECT_EQ(preprocess.last_dual_input_high_count, 0U);
  EXPECT_EQ(preprocess.last_dual_input_unknown_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_selected_unknown_count, 2U);
}

TEST(PreprocessDualExposureModeTest, LowOnlyKeepsOnlyLowExposure)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kLowOnly);
  auto msg = MakeExposureModeTestCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 3U);
  EXPECT_FLOAT_EQ(pcl_out->points[0].x, 1.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[1].x, 2.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[2].x, 5.0F);
  EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 3U);
  EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 0U);
  EXPECT_EQ(preprocess.last_dual_input_removed_count, 2U);
}

TEST(PreprocessDualExposureModeTest, HighOnlyKeepsOnlyHighExposure)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kHighOnly);
  auto msg = MakeExposureModeTestCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 2U);
  EXPECT_FLOAT_EQ(pcl_out->points[0].x, 3.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[1].x, 4.0F);
  EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 0U);
  EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_removed_count, 3U);
}

TEST(PreprocessDualExposureModeTest, StageBNearFarThresholdCountsByMode)
{
  auto run_mode = [](const DualExposureInputMode mode) {
    Preprocess preprocess;
    ConfigureMrdvsPreprocess(preprocess, mode, 6.0);
    auto msg = MakeStageBNearFarTestCloud();

    auto pcl_out = std::make_shared<PointCloudXYZI>();
    preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);
    return std::make_pair(preprocess, pcl_out);
  };

  {
    auto [preprocess, pcl_out] = run_mode(DualExposureInputMode::kDirectConcat);
    EXPECT_EQ(pcl_out->points.size(), 6U);
    EXPECT_EQ(preprocess.last_dual_input_low_count, 3U);
    EXPECT_EQ(preprocess.last_dual_input_high_count, 3U);
    EXPECT_EQ(preprocess.last_dual_input_low_near_count, 2U);
    EXPECT_EQ(preprocess.last_dual_input_low_far_removed_count, 1U);
    EXPECT_EQ(preprocess.last_dual_input_high_far_count, 2U);
    EXPECT_EQ(preprocess.last_dual_input_high_near_removed_count, 1U);
    EXPECT_EQ(preprocess.last_dual_input_roi_count_high_0_to_11[3], 1U);
    EXPECT_EQ(preprocess.last_dual_input_roi_count_high_0_to_11[4], 1U);
    EXPECT_EQ(preprocess.last_dual_input_roi_count_high_0_to_11[5], 1U);
  }

  {
    auto [preprocess, pcl_out] = run_mode(DualExposureInputMode::kLowOnly);
    EXPECT_EQ(pcl_out->points.size(), 3U);
    EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 3U);
    EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 0U);
  }

  {
    auto [preprocess, pcl_out] = run_mode(DualExposureInputMode::kHighOnly);
    EXPECT_EQ(pcl_out->points.size(), 3U);
    EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 0U);
    EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 3U);
  }

  {
    auto [preprocess, pcl_out] = run_mode(DualExposureInputMode::kNearFarOnceFusionNoComp);
    ASSERT_EQ(pcl_out->points.size(), 4U);
    EXPECT_FLOAT_EQ(pcl_out->points[0].x, 2.0F);
    EXPECT_FLOAT_EQ(pcl_out->points[1].x, 5.5F);
    EXPECT_FLOAT_EQ(pcl_out->points[2].x, 7.0F);
    EXPECT_FLOAT_EQ(pcl_out->points[3].x, 12.0F);
    EXPECT_EQ(preprocess.last_dual_input_low_count, 3U);
    EXPECT_EQ(preprocess.last_dual_input_high_count, 3U);
    EXPECT_EQ(preprocess.last_dual_input_low_near_count, 2U);
    EXPECT_EQ(preprocess.last_dual_input_low_far_removed_count, 1U);
    EXPECT_EQ(preprocess.last_dual_input_high_far_count, 2U);
    EXPECT_EQ(preprocess.last_dual_input_high_near_removed_count, 1U);
    EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 2U);
    EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 2U);
    EXPECT_EQ(preprocess.last_dual_input_removed_count, 2U);
    EXPECT_FALSE(preprocess.last_dual_input_fallback_applied);
  }
}

TEST(PreprocessDualExposureModeTest, StageBFallbackUsesLowNearWhenHighFarBelowMinimum)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kNearFarOnceFusionNoComp, 6.0, 2, 3);
  auto msg = MakeStageBNearFarTestCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 2U);
  EXPECT_FLOAT_EQ(pcl_out->points[0].x, 2.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[1].x, 5.5F);
  EXPECT_TRUE(preprocess.last_dual_input_fallback_applied);
  EXPECT_FALSE(preprocess.last_dual_input_fallback_to_direct_concat);
  EXPECT_EQ(preprocess.last_dual_input_fallback_reason, "high_far_below_min_use_low_near");
}

TEST(PreprocessDualExposureModeTest, StageCRoiCompOnceFusionUsesNearFarAndExistingUndistortPolicy)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kRoiCompOnceFusion, 6.0);
  auto msg = MakeStageBNearFarTestCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 4U);
  EXPECT_FLOAT_EQ(pcl_out->points[0].x, 2.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[1].x, 5.5F);
  EXPECT_FLOAT_EQ(pcl_out->points[2].x, 7.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[3].x, 12.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[0].curvature, 0.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[1].curvature, 0.001F);
  EXPECT_FLOAT_EQ(pcl_out->points[2].curvature, 0.004F);
  EXPECT_FLOAT_EQ(pcl_out->points[3].curvature, 0.005F);
  EXPECT_EQ(preprocess.last_dual_input_requested_mode_name, "roi_comp_once_fusion");
  EXPECT_EQ(preprocess.last_dual_input_effective_mode_name, "roi_comp_once_fusion");
  EXPECT_TRUE(preprocess.last_dual_input_roi_compensation_enabled);
  EXPECT_EQ(preprocess.last_dual_input_roi_compensation_policy, "use_existing_lio_undistort");
  EXPECT_EQ(preprocess.last_dual_input_reference_time_policy, "frame_end_existing_lio_undistort");
  EXPECT_EQ(preprocess.last_dual_input_deskew_audit_status, "passed_existing_per_point_undistort");
  EXPECT_EQ(preprocess.last_dual_input_double_deskew_guard_status, "passed_no_preprocess_coordinate_compensation");
  EXPECT_EQ(preprocess.last_dual_input_low_near_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_low_far_removed_count, 1U);
  EXPECT_EQ(preprocess.last_dual_input_high_far_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_high_near_removed_count, 1U);
  EXPECT_EQ(preprocess.last_dual_input_roi_count_high_0_to_11[3], 1U);
  EXPECT_EQ(preprocess.last_dual_input_roi_count_high_0_to_11[4], 1U);
  EXPECT_EQ(preprocess.last_dual_input_roi_count_high_0_to_11[5], 1U);
  EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_compensated_point_count, 4U);
  EXPECT_EQ(preprocess.last_dual_input_low_near_compensated_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_high_far_compensated_count, 2U);
  EXPECT_DOUBLE_EQ(preprocess.last_dual_input_reference_time_us, 1005.0);
  EXPECT_TRUE(std::isnan(preprocess.last_dual_input_compensation_magnitude_mean_m));
  EXPECT_FALSE(preprocess.last_dual_input_fallback_applied);
}

TEST(PreprocessDualExposureModeTest, StageCRoiCompFallbackReasonsAreExplicit)
{
  {
    Preprocess preprocess;
    ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kRoiCompOnceFusion, 6.0, 3, 0);
    auto msg = MakeStageBNearFarTestCloud();

    auto pcl_out = std::make_shared<PointCloudXYZI>();
    preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

    ASSERT_EQ(pcl_out->points.size(), 6U);
    EXPECT_TRUE(preprocess.last_dual_input_fallback_applied);
    EXPECT_TRUE(preprocess.last_dual_input_fallback_to_direct_concat);
    EXPECT_EQ(preprocess.last_dual_input_fallback_reason, "low_near_below_min_direct_concat_roi_comp");
  }

  {
    Preprocess preprocess;
    ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kRoiCompOnceFusion, 6.0, 2, 3);
    auto msg = MakeStageBNearFarTestCloud();

    auto pcl_out = std::make_shared<PointCloudXYZI>();
    preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

    ASSERT_EQ(pcl_out->points.size(), 2U);
    EXPECT_TRUE(preprocess.last_dual_input_fallback_applied);
    EXPECT_FALSE(preprocess.last_dual_input_fallback_to_direct_concat);
    EXPECT_EQ(preprocess.last_dual_input_fallback_reason, "high_far_below_min_use_low_near_roi_comp");
  }
}

TEST(PreprocessDualExposureModeTest, StageELowDominantKeepsLowNearAndHighFarWithExistingUndistortPolicy)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kDualExposureLowDominant, 6.0);
  auto msg = MakeStageBNearFarTestCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 4U);
  ASSERT_EQ(preprocess.last_dual_exposure_point_meta.size(), pcl_out->points.size());
  EXPECT_FLOAT_EQ(pcl_out->points[0].x, 2.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[1].x, 5.5F);
  EXPECT_FLOAT_EQ(pcl_out->points[2].x, 7.0F);
  EXPECT_FLOAT_EQ(pcl_out->points[3].x, 12.0F);
  EXPECT_EQ(preprocess.last_dual_input_requested_mode_name, "dual_exposure_low_dominant");
  EXPECT_EQ(preprocess.last_dual_input_effective_mode_name, "dual_exposure_low_dominant");
  EXPECT_TRUE(preprocess.last_dual_input_roi_compensation_enabled);
  EXPECT_EQ(preprocess.last_dual_input_roi_compensation_policy, "use_existing_lio_undistort");
  EXPECT_EQ(preprocess.last_dual_input_reference_time_policy, "frame_end_existing_lio_undistort");
  EXPECT_EQ(preprocess.last_dual_input_double_deskew_guard_status, "passed_no_preprocess_coordinate_compensation");
  EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_removed_count, 2U);

  const auto split = fast_livo::dual_exposure::SplitCloudByMetadata(pcl_out,
                                                                    preprocess.last_dual_exposure_point_meta);
  ASSERT_TRUE(split.metadata_valid);
  EXPECT_EQ(split.low_near->size(), 2U);
  EXPECT_EQ(split.high_far->size(), 2U);
  EXPECT_EQ(split.union_selected->size(), 4U);
}

TEST(PreprocessDualExposureModeTest, StageELowDominantHighFarBelowMinimumDoesNotDropLowStateGroup)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kDualExposureLowDominant, 6.0, 2, 3);
  auto msg = MakeStageBNearFarTestCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 4U);
  EXPECT_TRUE(preprocess.last_dual_input_fallback_applied);
  EXPECT_FALSE(preprocess.last_dual_input_fallback_to_direct_concat);
  EXPECT_EQ(preprocess.last_dual_input_fallback_reason, "high_supplement_insufficient");
  EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 2U);
}
