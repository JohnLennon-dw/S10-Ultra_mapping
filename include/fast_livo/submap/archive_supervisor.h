#ifndef FAST_LIVO_SUBMAP_ARCHIVE_SUPERVISOR_H_
#define FAST_LIVO_SUBMAP_ARCHIVE_SUPERVISOR_H_

#include "fast_livo/place/place_retrieval_types.h"
#include "fast_livo/place/place_verification_types.h"
#include "fast_livo/submap/keyframe_manager.h"
#include "fast_livo/submap/keyframe_selector.h"
#include "fast_livo/submap/scan_context_descriptor.h"
#include "fast_livo/submap/submap_manager.h"

namespace fast_livo::submap
{

class ArchiveSupervisor
{
public:
  void Configure(const ArchiveConfig &config);
  void OnLioFrame(const ArchiveFrameInput &input);

  const std::vector<KeyframeRecord> &Keyframes() const;
  const std::vector<SubmapRecord> &Submaps() const;
  std::size_t KeyframeCount() const;
  std::size_t SubmapCount() const;
  std::uint64_t CurrentEpochId() const;
  const ArchiveStatusSummary &Status() const;
  std::vector<fast_livo::place::PlaceEntry> BuildCommittedPlaceEntries() const;
  std::vector<fast_livo::place::VerificationEntry> BuildCommittedVerificationEntries() const;

private:
  static bool IsHealthyState(fast_livo::runtime::RuntimeState state);
  void UpdateStatusSummary();

  ArchiveConfig config_;
  KeyframeSelector keyframe_selector_;
  ScanContextDescriptor descriptor_builder_;
  KeyframeManager keyframe_manager_;
  SubmapManager submap_manager_;
  ArchiveStatusSummary status_;
  std::uint64_t current_epoch_id_ = 0;
  bool has_last_runtime_state_ = false;
  fast_livo::runtime::RuntimeState last_runtime_state_ = fast_livo::runtime::RuntimeState::kInit;
};

} // namespace fast_livo::submap

#endif
