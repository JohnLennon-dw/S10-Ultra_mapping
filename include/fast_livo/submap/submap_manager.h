#ifndef FAST_LIVO_SUBMAP_SUBMAP_MANAGER_H_
#define FAST_LIVO_SUBMAP_SUBMAP_MANAGER_H_

#include "fast_livo/submap/keyframe_types.h"

namespace fast_livo::submap
{

class SubmapManager
{
public:
  void Configure(const SubmapAssemblyConfig &config);

  SubmapUpdateResult OnAcceptedKeyframe(const KeyframeRecord &keyframe,
                                        bool state_boundary,
                                        fast_livo::runtime::RuntimeState boundary_previous_state);

  void FinalizeCurrent(SubmapClosingReason reason,
                       fast_livo::runtime::RuntimeState closing_state);

  const std::vector<SubmapRecord> &Records() const;
  const SubmapRecord *Current() const;
  std::size_t Size() const;
  void Clear();

private:
  struct ThresholdDecision
  {
    bool should_close = false;
    SubmapClosingReason reason = SubmapClosingReason::kOpen;
  };

  void OpenNewSubmap(const KeyframeRecord &keyframe);
  void AppendToCurrent(const KeyframeRecord &keyframe);
  ThresholdDecision EvaluateThresholds(const KeyframeRecord &candidate) const;
  static double PoseDistanceMeters(const Eigen::Matrix4d &lhs, const Eigen::Matrix4d &rhs);
  static double StampDeltaSeconds(const rclcpp::Time &lhs, const rclcpp::Time &rhs);

  SubmapAssemblyConfig config_;
  std::uint64_t next_submap_id_ = 0;
  std::vector<SubmapRecord> records_;
  Eigen::Matrix4d current_last_pose_ = Eigen::Matrix4d::Identity();
  bool has_current_last_pose_ = false;
};

} // namespace fast_livo::submap

#endif
