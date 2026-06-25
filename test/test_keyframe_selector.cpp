#include "fast_livo/submap/keyframe_selector.h"

#include <gtest/gtest.h>

using fast_livo::runtime::RuntimeState;
using fast_livo::submap::ArchiveFrameInput;
using fast_livo::submap::KeyframeRecord;
using fast_livo::submap::KeyframeSelectionReason;
using fast_livo::submap::KeyframeSelector;
using fast_livo::submap::KeyframeSelectorConfig;

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

ArchiveFrameInput MakeInput(const double stamp_sec,
                            const Eigen::Vector3d &translation,
                            const RuntimeState state,
                            const int feature_num = 400,
                            const double residual = 0.03,
                            const bool reliable = true)
{
  ArchiveFrameInput input;
  input.update_time_sec = stamp_sec;
  input.T_w_l = Eigen::Matrix4d::Identity();
  input.T_w_l.block<3, 1>(0, 3) = translation;
  input.T_w_i = input.T_w_l;
  input.runtime_snapshot.state = state;
  input.effective_feature_num = feature_num;
  input.average_residual = residual;
  input.measurement_reliable = reliable;
  return input;
}

KeyframeRecord MakeLastKeyframe(const double stamp_sec,
                                const Eigen::Vector3d &translation,
                                const RuntimeState state = RuntimeState::kTracking)
{
  KeyframeRecord record;
  record.stamp = rclcpp::Time(static_cast<std::int64_t>(stamp_sec * 1e9), RCL_ROS_TIME);
  record.T_w_l = Eigen::Matrix4d::Identity();
  record.T_w_l.block<3, 1>(0, 3) = translation;
  record.state = state;
  return record;
}
} // namespace

TEST(KeyframeSelectorTest, CreatesBootstrapKeyframeWithoutPreviousRecord)
{
  KeyframeSelector selector;
  selector.Configure(KeyframeSelectorConfig{});

  const auto decision = selector.Evaluate(MakeInput(1.0, Eigen::Vector3d::Zero(), RuntimeState::kTracking), nullptr, false);
  EXPECT_TRUE(decision.create_keyframe);
  EXPECT_EQ(decision.reason, KeyframeSelectionReason::kBootstrap);
  EXPECT_TRUE(decision.commit_eligible);
}

TEST(KeyframeSelectorTest, TranslationRotationAndTimeThresholdsTriggerKeyframes)
{
  KeyframeSelector selector;
  KeyframeSelectorConfig config;
  config.min_translation_m = 0.2;
  config.min_rotation_deg = 5.0;
  config.max_dt_sec = 1.5;
  selector.Configure(config);

  const auto last = MakeLastKeyframe(1.0, Eigen::Vector3d::Zero());

  auto translation_input = MakeInput(1.1, Eigen::Vector3d(0.25, 0.0, 0.0), RuntimeState::kTracking);
  auto decision = selector.Evaluate(translation_input, &last, false);
  EXPECT_TRUE(decision.create_keyframe);
  EXPECT_EQ(decision.reason, KeyframeSelectionReason::kTranslation);

  auto rotation_input = MakeInput(1.1, Eigen::Vector3d::Zero(), RuntimeState::kTracking);
  rotation_input.T_w_l.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(10.0 * kDegToRad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  decision = selector.Evaluate(rotation_input, &last, false);
  EXPECT_TRUE(decision.create_keyframe);
  EXPECT_EQ(decision.reason, KeyframeSelectionReason::kRotation);

  const auto time_input = MakeInput(3.0, Eigen::Vector3d::Zero(), RuntimeState::kTracking);
  decision = selector.Evaluate(time_input, &last, false);
  EXPECT_TRUE(decision.create_keyframe);
  EXPECT_EQ(decision.reason, KeyframeSelectionReason::kTime);
}

TEST(KeyframeSelectorTest, StateBoundaryForcesKeyframe)
{
  KeyframeSelector selector;
  selector.Configure(KeyframeSelectorConfig{});

  const auto last = MakeLastKeyframe(1.0, Eigen::Vector3d::Zero());
  const auto input = MakeInput(1.05, Eigen::Vector3d::Zero(), RuntimeState::kDegraded);
  const auto decision = selector.Evaluate(input, &last, true);

  EXPECT_TRUE(decision.create_keyframe);
  EXPECT_EQ(decision.reason, KeyframeSelectionReason::kStateBoundary);
  EXPECT_FALSE(decision.commit_eligible);
}

TEST(KeyframeSelectorTest, CommitEligibilityRequiresHealthyReliableTracking)
{
  KeyframeSelector selector;
  KeyframeSelectorConfig config;
  config.commit_min_features = 200;
  config.commit_max_residual = 0.08;
  selector.Configure(config);

  const auto last = MakeLastKeyframe(1.0, Eigen::Vector3d::Zero());

  auto degraded = MakeInput(2.5, Eigen::Vector3d(0.3, 0.0, 0.0), RuntimeState::kDegraded);
  auto decision = selector.Evaluate(degraded, &last, false);
  EXPECT_FALSE(decision.commit_eligible);

  auto low_feature = MakeInput(2.5, Eigen::Vector3d(0.3, 0.0, 0.0), RuntimeState::kTracking, 50);
  decision = selector.Evaluate(low_feature, &last, false);
  EXPECT_FALSE(decision.commit_eligible);

  auto high_residual = MakeInput(2.5, Eigen::Vector3d(0.3, 0.0, 0.0), RuntimeState::kTracking, 300, 0.2);
  decision = selector.Evaluate(high_residual, &last, false);
  EXPECT_FALSE(decision.commit_eligible);

  auto unreliable = MakeInput(2.5, Eigen::Vector3d(0.3, 0.0, 0.0), RuntimeState::kTracking, 300, 0.03, false);
  decision = selector.Evaluate(unreliable, &last, false);
  EXPECT_FALSE(decision.commit_eligible);
}

TEST(KeyframeSelectorTest, ReturnsNoKeyframeWhenThresholdsNotMet)
{
  KeyframeSelector selector;
  KeyframeSelectorConfig config;
  config.min_translation_m = 1.0;
  config.min_rotation_deg = 20.0;
  config.max_dt_sec = 5.0;
  selector.Configure(config);

  const auto last = MakeLastKeyframe(1.0, Eigen::Vector3d::Zero());
  const auto input = MakeInput(1.5, Eigen::Vector3d(0.1, 0.0, 0.0), RuntimeState::kTracking);
  const auto decision = selector.Evaluate(input, &last, false);

  EXPECT_FALSE(decision.create_keyframe);
  EXPECT_EQ(decision.reason, KeyframeSelectionReason::kNone);
}
