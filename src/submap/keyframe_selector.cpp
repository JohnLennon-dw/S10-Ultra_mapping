#include "fast_livo/submap/keyframe_selector.h"

#include <algorithm>
#include <cmath>

namespace fast_livo::submap
{
namespace
{
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

double RotationAngleDegrees(const Eigen::Matrix4d &lhs, const Eigen::Matrix4d &rhs)
{
  const Eigen::Matrix3d relative = lhs.block<3, 3>(0, 0).transpose() * rhs.block<3, 3>(0, 0);
  const double trace = std::clamp((relative.trace() - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(trace) * kRadToDeg;
}
} // namespace

void KeyframeSelector::Configure(const KeyframeSelectorConfig &config)
{
  config_ = config;
}

KeyframeSelectionDecision KeyframeSelector::Evaluate(const ArchiveFrameInput &input,
                                                     const KeyframeRecord *last_keyframe,
                                                     const bool force_state_boundary) const
{
  KeyframeSelectionDecision decision;
  decision.commit_eligible =
      input.runtime_snapshot.state == fast_livo::runtime::RuntimeState::kTracking &&
      input.measurement_reliable &&
      input.effective_feature_num >= config_.commit_min_features &&
      input.average_residual <= config_.commit_max_residual;

  if (force_state_boundary)
  {
    decision.create_keyframe = true;
    decision.reason = KeyframeSelectionReason::kStateBoundary;
    return decision;
  }

  if (last_keyframe == nullptr)
  {
    decision.create_keyframe = true;
    decision.reason = KeyframeSelectionReason::kBootstrap;
    return decision;
  }

  const Eigen::Vector3d current_t = input.T_w_l.block<3, 1>(0, 3);
  const Eigen::Vector3d previous_t = last_keyframe->T_w_l.block<3, 1>(0, 3);
  decision.delta_translation_m = (current_t - previous_t).norm();
  decision.delta_rotation_deg = RotationAngleDegrees(last_keyframe->T_w_l, input.T_w_l);
  decision.delta_t_sec = std::max(0.0, input.update_time_sec - last_keyframe->stamp.seconds());

  if (decision.delta_translation_m >= config_.min_translation_m)
  {
    decision.create_keyframe = true;
    decision.reason = KeyframeSelectionReason::kTranslation;
  }
  else if (decision.delta_rotation_deg >= config_.min_rotation_deg)
  {
    decision.create_keyframe = true;
    decision.reason = KeyframeSelectionReason::kRotation;
  }
  else if (decision.delta_t_sec >= config_.max_dt_sec)
  {
    decision.create_keyframe = true;
    decision.reason = KeyframeSelectionReason::kTime;
  }

  return decision;
}

} // namespace fast_livo::submap
