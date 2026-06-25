#include "pointcloud2_test_utils.h"

#include "dual_exposure_processor.h"
#include "preprocess.h"
#include "voxel_map.h"

#include <gtest/gtest.h>

namespace
{

void ConfigureMrdvsPreprocess(Preprocess &preprocess,
                              const DualExposureInputMode mode,
                              const double near_far_threshold_m = 6.0)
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
  preprocess.configureDualExposureProcessor(dual_config);
}

sensor_msgs::msg::PointCloud2 MakeNearFarCloud()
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

VoxelMapConfig MakeVoxelConfig()
{
  VoxelMapConfig config{};
  config.max_voxel_size_ = 1.0;
  config.max_layer_ = 1;
  config.max_iterations_ = 1;
  config.layer_init_num_ = {5};
  config.max_points_num_ = 20;
  config.planner_threshold_ = 0.01;
  config.beam_err_ = 0.01;
  config.dept_err_ = 0.01;
  config.sigma_num_ = 3.0;
  config.feature_stats_log_interval_ = 1;
  config.min_effective_features_ = 0;
  config.max_average_residual_ = 0.0;
  config.constraint_mode_ = "plane";
  config.cylinder_axis_ = Eigen::Vector3d::UnitX();
  return config;
}

PointCloudXYZI::Ptr MakeSimpleCloud()
{
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
  PointType p;
  p.x = 1.0F;
  p.y = 0.0F;
  p.z = 0.5F;
  p.intensity = 1.0F;
  cloud->push_back(p);
  p.x = 2.0F;
  p.y = 0.0F;
  p.z = 0.5F;
  cloud->push_back(p);
  return cloud;
}

} // namespace

TEST(DualExposureStageD1MetadataTest, ProposedModeParsesAndPreprocessNoLongerStageCFallbacks)
{
  bool recognized = false;
  EXPECT_EQ(fast_livo::dual_exposure::ParseInputMode("proposed_roi_sequential", &recognized),
            DualExposureInputMode::kProposedRoiSequential);
  EXPECT_TRUE(recognized);
  EXPECT_TRUE(fast_livo::dual_exposure::IsSequentialUpdateMode(DualExposureInputMode::kProposedRoiSequential));
  EXPECT_FALSE(fast_livo::dual_exposure::IsSequentialUpdateMode(DualExposureInputMode::kDirectConcat));
  EXPECT_FALSE(fast_livo::dual_exposure::IsSequentialUpdateMode(DualExposureInputMode::kRoiCompOnceFusion));
  EXPECT_FALSE(fast_livo::dual_exposure::IsAdaptiveSequentialUpdateMode(DualExposureInputMode::kProposedRoiSequential));

  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kProposedRoiSequential, 6.0);
  auto msg = MakeNearFarCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 4U);
  EXPECT_FALSE(preprocess.last_dual_input_fallback_applied);
  EXPECT_FALSE(preprocess.last_dual_input_fallback_to_direct_concat);
  EXPECT_EQ(preprocess.last_dual_input_requested_mode_name, "proposed_roi_sequential");
  EXPECT_EQ(preprocess.last_dual_input_effective_mode_name, "proposed_roi_sequential");
  EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_removed_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_double_deskew_guard_status,
            "passed_no_preprocess_coordinate_compensation");
}

TEST(DualExposureStageD1MetadataTest, AdaptiveModesParseAndUseSequentialPreprocessContract)
{
  bool recognized = false;
  EXPECT_EQ(fast_livo::dual_exposure::ParseInputMode("adaptive_roi_sequential_candidate3", &recognized),
            DualExposureInputMode::kAdaptiveRoiSequentialCandidate3);
  EXPECT_TRUE(recognized);
  EXPECT_EQ(fast_livo::dual_exposure::ParseInputMode("adaptive_roi_seq_c4", &recognized),
            DualExposureInputMode::kAdaptiveRoiSequentialCandidate4);
  EXPECT_TRUE(recognized);
  EXPECT_TRUE(fast_livo::dual_exposure::IsSequentialUpdateMode(DualExposureInputMode::kAdaptiveRoiSequentialCandidate3));
  EXPECT_TRUE(fast_livo::dual_exposure::IsSequentialUpdateMode(DualExposureInputMode::kAdaptiveRoiSequentialCandidate4));
  EXPECT_TRUE(fast_livo::dual_exposure::IsAdaptiveSequentialUpdateMode(DualExposureInputMode::kAdaptiveRoiSequentialCandidate3));
  EXPECT_TRUE(fast_livo::dual_exposure::IsAdaptiveSequentialUpdateMode(DualExposureInputMode::kAdaptiveRoiSequentialCandidate4));
  EXPECT_FALSE(fast_livo::dual_exposure::IsAdaptiveSequentialUpdateMode(DualExposureInputMode::kDirectConcat));

  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kAdaptiveRoiSequentialCandidate3, 6.0);
  auto msg = MakeNearFarCloud();
  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 4U);
  ASSERT_EQ(preprocess.last_dual_exposure_point_meta.size(), pcl_out->points.size());
  EXPECT_EQ(preprocess.last_dual_input_requested_mode_name, "adaptive_roi_sequential_candidate3");
  EXPECT_EQ(preprocess.last_dual_input_effective_mode_name, "adaptive_roi_sequential_candidate3");
  EXPECT_EQ(preprocess.last_dual_input_double_deskew_guard_status,
            "passed_no_preprocess_coordinate_compensation");
}

TEST(DualExposureStageEMetadataTest, LowDominantModeAndAliasesParse)
{
  bool recognized = false;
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
  EXPECT_TRUE(fast_livo::dual_exposure::IsLowDominantMode(DualExposureInputMode::kDualExposureLowDominant));
  EXPECT_FALSE(fast_livo::dual_exposure::IsLowDominantMode(DualExposureInputMode::kDirectConcat));
  EXPECT_FALSE(fast_livo::dual_exposure::IsSequentialUpdateMode(DualExposureInputMode::kDualExposureLowDominant));
  EXPECT_FALSE(fast_livo::dual_exposure::IsAdaptiveSequentialUpdateMode(DualExposureInputMode::kDualExposureLowDominant));
}

TEST(DualExposureStageEMetadataTest, LowDominantPreprocessPreservesSplitMetadataAndNoDoubleDeskew)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kDualExposureLowDominant, 6.0);
  auto msg = MakeNearFarCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 4U);
  ASSERT_EQ(preprocess.last_dual_exposure_point_meta.size(), pcl_out->points.size());
  EXPECT_EQ(preprocess.last_dual_input_requested_mode_name, "dual_exposure_low_dominant");
  EXPECT_EQ(preprocess.last_dual_input_effective_mode_name, "dual_exposure_low_dominant");
  EXPECT_EQ(preprocess.last_dual_input_selected_low_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_selected_high_count, 2U);
  EXPECT_EQ(preprocess.last_dual_input_double_deskew_guard_status,
            "passed_no_preprocess_coordinate_compensation");

  const auto split = fast_livo::dual_exposure::SplitCloudByMetadata(pcl_out,
                                                                    preprocess.last_dual_exposure_point_meta);
  ASSERT_TRUE(split.metadata_valid);
  EXPECT_EQ(split.low_near->size(), 2U);
  EXPECT_EQ(split.high_far->size(), 2U);
  EXPECT_EQ(split.union_selected->size(), 4U);
}

TEST(DualExposureStageD1MetadataTest, MetadataSideChannelStaysAlignedWithSelectedCloud)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kProposedRoiSequential, 6.0);
  auto msg = MakeNearFarCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);

  ASSERT_EQ(pcl_out->points.size(), 4U);
  ASSERT_EQ(preprocess.last_dual_exposure_point_meta.size(), pcl_out->points.size());

  const auto &meta = preprocess.last_dual_exposure_point_meta;
  EXPECT_FLOAT_EQ(pcl_out->points[0].x, 2.0F);
  EXPECT_EQ(meta[0].exposure_id, 0);
  EXPECT_EQ(meta[0].roi_index, 0);
  EXPECT_EQ(meta[0].group_label, static_cast<int>(DualExposurePointGroupLabel::kLowNear));
  EXPECT_DOUBLE_EQ(meta[0].timestamp_us, 1000.0);
  EXPECT_DOUBLE_EQ(meta[0].range, 2.0);

  EXPECT_EQ(meta[1].group_label, static_cast<int>(DualExposurePointGroupLabel::kLowNear));
  EXPECT_EQ(meta[2].group_label, static_cast<int>(DualExposurePointGroupLabel::kHighFar));
  EXPECT_EQ(meta[3].group_label, static_cast<int>(DualExposurePointGroupLabel::kHighFar));

  const auto split = fast_livo::dual_exposure::SplitCloudByMetadata(pcl_out, meta);
  ASSERT_TRUE(split.metadata_valid);
  ASSERT_EQ(split.low_near->size(), 2U);
  ASSERT_EQ(split.high_far->size(), 2U);
  ASSERT_EQ(split.union_selected->size(), 4U);
  EXPECT_FLOAT_EQ(split.low_near->points[0].curvature, 0.0F);
  EXPECT_FLOAT_EQ(split.high_far->points[0].curvature, 0.004F);
}

TEST(DualExposureStageD1MetadataTest, MetadataSizeMismatchIsRejectedBySplitHelper)
{
  Preprocess preprocess;
  ConfigureMrdvsPreprocess(preprocess, DualExposureInputMode::kProposedRoiSequential, 6.0);
  auto msg = MakeNearFarCloud();

  auto pcl_out = std::make_shared<PointCloudXYZI>();
  preprocess.process(std::make_shared<sensor_msgs::msg::PointCloud2>(msg), pcl_out);
  auto bad_meta = preprocess.last_dual_exposure_point_meta;
  ASSERT_FALSE(bad_meta.empty());
  bad_meta.pop_back();

  const auto split = fast_livo::dual_exposure::SplitCloudByMetadata(pcl_out, bad_meta);
  EXPECT_FALSE(split.metadata_valid);
  EXPECT_TRUE(split.low_near->empty());
  EXPECT_TRUE(split.high_far->empty());
  EXPECT_TRUE(split.union_selected->empty());
}

TEST(DualExposureStageD1MetadataTest, SequentialGateCandidatesAreDiagnosticsOnlyPredicates)
{
  fast_livo::dual_exposure::SequentialGateCandidateInput strong_high;
  strong_high.high_update_attempted = true;
  strong_high.high_effective_feature_num = 600;
  strong_high.low_average_residual = 0.010;
  strong_high.high_average_residual = 0.011;
  strong_high.high_delta_p_norm_m = 0.015;
  strong_high.high_delta_rot_deg = 0.20;
  const auto strong_decision = fast_livo::dual_exposure::EvaluateSequentialGateCandidates(strong_high);
  EXPECT_TRUE(strong_decision.candidate_1_feature_count);
  EXPECT_TRUE(strong_decision.candidate_2_residual_ratio);
  EXPECT_TRUE(strong_decision.candidate_3_combined);
  EXPECT_TRUE(strong_decision.candidate_4_conservative);

  fast_livo::dual_exposure::SequentialGateCandidateInput weak_high = strong_high;
  weak_high.high_effective_feature_num = 250;
  weak_high.high_average_residual = 0.020;
  weak_high.high_delta_p_norm_m = 0.040;
  weak_high.high_delta_rot_deg = 0.60;
  const auto weak_decision = fast_livo::dual_exposure::EvaluateSequentialGateCandidates(weak_high);
  EXPECT_FALSE(weak_decision.candidate_1_feature_count);
  EXPECT_FALSE(weak_decision.candidate_2_residual_ratio);
  EXPECT_FALSE(weak_decision.candidate_3_combined);
  EXPECT_FALSE(weak_decision.candidate_4_conservative);

  weak_high.high_update_attempted = false;
  weak_high.high_effective_feature_num = 10000;
  weak_high.high_average_residual = 0.0;
  weak_high.high_delta_p_norm_m = 0.0;
  weak_high.high_delta_rot_deg = 0.0;
  const auto not_attempted_decision = fast_livo::dual_exposure::EvaluateSequentialGateCandidates(weak_high);
  EXPECT_FALSE(not_attempted_decision.candidate_1_feature_count);
  EXPECT_FALSE(not_attempted_decision.candidate_2_residual_ratio);
  EXPECT_FALSE(not_attempted_decision.candidate_3_combined);
  EXPECT_FALSE(not_attempted_decision.candidate_4_conservative);
}

TEST(DualExposureStageD1MetadataTest, AdaptiveGateAcceptRejectAndCandidate4IsConservative)
{
  fast_livo::dual_exposure::SequentialGateCandidateInput c3_only;
  c3_only.high_update_attempted = true;
  c3_only.high_effective_feature_num = 400;
  c3_only.low_average_residual = 0.010;
  c3_only.high_average_residual = 0.014;
  c3_only.high_delta_p_norm_m = 0.025;
  c3_only.high_delta_rot_deg = 0.40;

  const auto c3_decision = fast_livo::dual_exposure::EvaluateAdaptiveSequentialGate(
      DualExposureInputMode::kAdaptiveRoiSequentialCandidate3, c3_only);
  const auto c4_decision = fast_livo::dual_exposure::EvaluateAdaptiveSequentialGate(
      DualExposureInputMode::kAdaptiveRoiSequentialCandidate4, c3_only);
  EXPECT_TRUE(c3_decision.is_adaptive_mode);
  EXPECT_STREQ(c3_decision.gate_type, "candidate3");
  EXPECT_TRUE(c3_decision.gate_pass);
  EXPECT_STREQ(c3_decision.reject_reason, "none");
  EXPECT_TRUE(c4_decision.is_adaptive_mode);
  EXPECT_STREQ(c4_decision.gate_type, "candidate4");
  EXPECT_FALSE(c4_decision.gate_pass);
  EXPECT_STREQ(c4_decision.reject_reason, "adaptive_gate_rejected");

  c3_only.high_delta_p_norm_m = 0.04;
  const auto c3_reject = fast_livo::dual_exposure::EvaluateAdaptiveSequentialGate(
      DualExposureInputMode::kAdaptiveRoiSequentialCandidate3, c3_only);
  EXPECT_FALSE(c3_reject.gate_pass);
  EXPECT_STREQ(c3_reject.reject_reason, "adaptive_gate_rejected");

  const auto proposed_decision = fast_livo::dual_exposure::EvaluateAdaptiveSequentialGate(
      DualExposureInputMode::kProposedRoiSequential, c3_only);
  EXPECT_FALSE(proposed_decision.is_adaptive_mode);
  EXPECT_FALSE(proposed_decision.gate_pass);
  EXPECT_STREQ(proposed_decision.reject_reason, "not_adaptive");
}

TEST(VoxelMapStageD1HelperTest, BeginFrameBookkeepingRunsOnceAndEndAggregatesDiagnostics)
{
  auto config = MakeVoxelConfig();
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> map;
  VoxelMapManager manager(config, map);
  manager.extR_.setIdentity();
  manager.extT_.setZero();
  manager.scan_count = 10;
  StatesGroup propagated = manager.state_;

  const auto context = manager.BeginFrameMeasurementUpdate(propagated);
  EXPECT_EQ(manager.scan_count, 11);
  EXPECT_FALSE(context.frozen);

  MeasurementUpdateStageDiagnostics low;
  low.stage_name = "low_near";
  low.ok = false;
  low.input_feature_num = 4;
  low.downsampled_feature_num = 2;
  low.effective_feature_num = 2;
  low.average_residual = 0.10;

  MeasurementUpdateStageDiagnostics high;
  high.stage_name = "high_far";
  high.ok = true;
  high.input_feature_num = 6;
  high.downsampled_feature_num = 3;
  high.effective_feature_num = 3;
  high.average_residual = 0.90;

  manager.EndSequentialMeasurementUpdate({low, high});

  EXPECT_EQ(manager.scan_count, 11);
  EXPECT_FALSE(manager.last_measurement_reliable_);
  EXPECT_EQ(manager.last_effective_feature_num_, 5);
  EXPECT_EQ(manager.last_input_feature_num_, 10);
  EXPECT_EQ(manager.last_downsampled_feature_num_, 5);
  EXPECT_NEAR(manager.last_average_residual_, (0.10 * 2.0 + 0.90 * 3.0) / 5.0, 1e-12);
  EXPECT_EQ(manager.consecutive_bad_measurements_, 1);
}

TEST(VoxelMapStageD1HelperTest, BuildMapUpdatePointsForCloudDoesNotUpdateMapOrState)
{
  auto config = MakeVoxelConfig();
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> map;
  VoxelMapManager manager(config, map);
  manager.extR_.setIdentity();
  manager.extT_.setZero();
  manager.state_.pos_end = Eigen::Vector3d(1.0, 2.0, 3.0);
  const StatesGroup state_before = manager.state_;

  const auto map_points = manager.BuildMapUpdatePointsForCloud(MakeSimpleCloud(), manager.state_);

  ASSERT_EQ(map_points.size(), 2U);
  EXPECT_TRUE(manager.voxel_map_.empty());
  EXPECT_DOUBLE_EQ(manager.state_.pos_end.x(), state_before.pos_end.x());
  EXPECT_DOUBLE_EQ(manager.state_.pos_end.y(), state_before.pos_end.y());
  EXPECT_DOUBLE_EQ(manager.state_.pos_end.z(), state_before.pos_end.z());
  EXPECT_NEAR(map_points[0].point_w.x(), 2.0, 1e-12);
  EXPECT_NEAR(map_points[0].point_w.y(), 2.0, 1e-12);
  EXPECT_NEAR(map_points[0].point_w.z(), 3.5, 1e-12);
}

TEST(VoxelMapStageD1MockFlowTest, SequentialOrderStateHandoffAndMapOnce)
{
  auto config = MakeVoxelConfig();
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> map;
  VoxelMapManager manager(config, map);
  manager.extR_.setIdentity();
  manager.extT_.setZero();
  StatesGroup propagated = manager.state_;

  std::vector<std::string> events;
  int low_update_calls = 0;
  int high_update_calls = 0;
  int map_update_calls = 0;
  Eigen::Vector3d high_prior_position = Eigen::Vector3d::Zero();

  auto low_update = [&]() {
    events.push_back("low_update");
    ++low_update_calls;
    manager.state_.pos_end.x() += 1.0;
    MeasurementUpdateStageDiagnostics diag;
    diag.stage_name = "low_near";
    diag.ok = true;
    diag.effective_feature_num = 2;
    diag.average_residual = 0.10;
    return diag;
  };
  auto high_update = [&]() {
    events.push_back("high_update");
    ++high_update_calls;
    high_prior_position = manager.state_.pos_end;
    manager.state_.pos_end.y() += 2.0;
    MeasurementUpdateStageDiagnostics diag;
    diag.stage_name = "high_far";
    diag.ok = true;
    diag.effective_feature_num = 3;
    diag.average_residual = 0.20;
    return diag;
  };
  auto map_update = [&]() {
    events.push_back("map_update");
    ++map_update_calls;
  };

  manager.BeginFrameMeasurementUpdate(propagated);
  const auto low_diag = low_update();
  const auto high_diag = high_update();
  manager.EndSequentialMeasurementUpdate({low_diag, high_diag});
  map_update();

  ASSERT_EQ(events.size(), 3U);
  EXPECT_EQ(events[0], "low_update");
  EXPECT_EQ(events[1], "high_update");
  EXPECT_EQ(events[2], "map_update");
  EXPECT_EQ(low_update_calls, 1);
  EXPECT_EQ(high_update_calls, 1);
  EXPECT_EQ(map_update_calls, 1);
  EXPECT_EQ(manager.scan_count, 1);
  EXPECT_DOUBLE_EQ(high_prior_position.x(), 1.0);
  EXPECT_DOUBLE_EQ(high_prior_position.y(), 0.0);
  EXPECT_TRUE(manager.last_measurement_reliable_);
  EXPECT_EQ(manager.last_effective_feature_num_, 5);
  EXPECT_NEAR(manager.last_average_residual_, (0.10 * 2.0 + 0.20 * 3.0) / 5.0, 1e-12);
}

TEST(VoxelMapStageD2MockFlowTest, HighFailureKeepsLowStateAndAggregatesAcceptedLowDiagnostics)
{
  auto config = MakeVoxelConfig();
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> map;
  VoxelMapManager manager(config, map);
  manager.extR_.setIdentity();
  manager.extT_.setZero();
  StatesGroup propagated = manager.state_;

  manager.BeginFrameMeasurementUpdate(propagated);

  MeasurementUpdateStageDiagnostics low;
  low.stage_name = "low_near";
  low.ok = true;
  low.input_feature_num = 10;
  low.downsampled_feature_num = 8;
  low.effective_feature_num = 6;
  low.average_residual = 0.02;

  MeasurementUpdateStageDiagnostics high;
  high.stage_name = "high_far";
  high.ok = false;
  high.input_feature_num = 5;
  high.downsampled_feature_num = 4;
  high.effective_feature_num = 0;
  high.average_residual = 0.0;

  // Stage D-2 policy: the failed high update is reported separately by the
  // caller, but it is not part of the accepted final-state aggregation because
  // the helper rolls back to the low-updated state on high failure.
  manager.EndSequentialMeasurementUpdate({low});

  EXPECT_TRUE(manager.last_measurement_reliable_);
  EXPECT_FALSE(manager.last_measurement_frozen_);
  EXPECT_EQ(manager.last_effective_feature_num_, low.effective_feature_num);
  EXPECT_EQ(manager.last_input_feature_num_, low.input_feature_num);
  EXPECT_EQ(manager.last_downsampled_feature_num_, low.downsampled_feature_num);
  EXPECT_DOUBLE_EQ(manager.last_average_residual_, low.average_residual);
  EXPECT_EQ(manager.consecutive_bad_measurements_, 0);
}

TEST(VoxelMapStageEMockFlowTest, LowDominantUsesLowUpdateOnlyAndMapOnce)
{
  auto config = MakeVoxelConfig();
  std::unordered_map<VOXEL_LOCATION, VoxelOctoTree *> map;
  VoxelMapManager manager(config, map);
  manager.extR_.setIdentity();
  manager.extT_.setZero();
  StatesGroup propagated = manager.state_;

  int low_update_calls = 0;
  int high_state_update_calls = 0;
  int map_update_calls = 0;
  int high_supplement_output_calls = 0;
  std::vector<std::string> events;

  manager.BeginFrameMeasurementUpdate(propagated);
  auto low_update = [&]() {
    events.push_back("low_state_update");
    ++low_update_calls;
    manager.state_.pos_end.x() += 1.0;
    MeasurementUpdateStageDiagnostics diag;
    diag.stage_name = "low_dominant_low_near";
    diag.ok = true;
    diag.input_feature_num = 10;
    diag.downsampled_feature_num = 8;
    diag.effective_feature_num = 6;
    diag.average_residual = 0.02;
    return diag;
  };
  auto high_supplement_output = [&]() {
    events.push_back("high_supplement_output_only");
    ++high_supplement_output_calls;
  };
  auto map_update = [&]() {
    events.push_back("active_low_map_update");
    ++map_update_calls;
  };

  const auto low_diag = low_update();
  // Stage E-2 policy: high_far is output-only supplement and must not call a
  // second measurement update.
  high_supplement_output();
  manager.EndSequentialMeasurementUpdate({low_diag});
  map_update();

  EXPECT_EQ(low_update_calls, 1);
  EXPECT_EQ(high_state_update_calls, 0);
  EXPECT_EQ(high_supplement_output_calls, 1);
  EXPECT_EQ(map_update_calls, 1);
  EXPECT_EQ(manager.scan_count, 1);
  ASSERT_EQ(events.size(), 3U);
  EXPECT_EQ(events[0], "low_state_update");
  EXPECT_EQ(events[1], "high_supplement_output_only");
  EXPECT_EQ(events[2], "active_low_map_update");
  EXPECT_TRUE(manager.last_measurement_reliable_);
  EXPECT_EQ(manager.last_effective_feature_num_, low_diag.effective_feature_num);
  EXPECT_DOUBLE_EQ(manager.last_average_residual_, low_diag.average_residual);
}
