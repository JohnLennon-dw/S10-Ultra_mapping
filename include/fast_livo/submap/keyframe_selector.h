#ifndef FAST_LIVO_SUBMAP_KEYFRAME_SELECTOR_H_
#define FAST_LIVO_SUBMAP_KEYFRAME_SELECTOR_H_

#include "fast_livo/submap/keyframe_types.h"

namespace fast_livo::submap
{

class KeyframeSelector
{
public:
  void Configure(const KeyframeSelectorConfig &config);

  KeyframeSelectionDecision Evaluate(const ArchiveFrameInput &input,
                                     const KeyframeRecord *last_keyframe,
                                     bool force_state_boundary) const;

private:
  KeyframeSelectorConfig config_;
};

} // namespace fast_livo::submap

#endif
