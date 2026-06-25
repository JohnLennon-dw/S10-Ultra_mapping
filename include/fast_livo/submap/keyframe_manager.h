#ifndef FAST_LIVO_SUBMAP_KEYFRAME_MANAGER_H_
#define FAST_LIVO_SUBMAP_KEYFRAME_MANAGER_H_

#include "fast_livo/submap/keyframe_types.h"

namespace fast_livo::submap
{

class KeyframeManager
{
public:
  void Configure(const ArchiveConfig &config);

  KeyframeRecord &Append(const ArchiveFrameInput &input,
                         std::uint64_t map_epoch_id,
                         bool is_committed);

  KeyframeRecord *LastKeyframe();
  const KeyframeRecord *LastKeyframe() const;
  KeyframeRecord *FindById(std::uint64_t id);
  const KeyframeRecord *FindById(std::uint64_t id) const;

  const std::vector<KeyframeRecord> &Records() const;
  std::size_t Size() const;
  void Clear();

private:
  static rclcpp::Time SecToRosTime(double stamp_sec);

  ArchiveConfig config_;
  std::uint64_t next_keyframe_id_ = 0;
  std::vector<KeyframeRecord> records_;
};

} // namespace fast_livo::submap

#endif
