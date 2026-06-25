#ifndef FAST_LIVO_SUBMAP_SCAN_CONTEXT_DESCRIPTOR_H_
#define FAST_LIVO_SUBMAP_SCAN_CONTEXT_DESCRIPTOR_H_

#include "fast_livo/submap/keyframe_types.h"

namespace fast_livo::submap
{

struct ScanContextBuildResult
{
  bool ready = false;
  ScanContextDescriptorType descriptor;
};

class ScanContextDescriptor
{
public:
  ScanContextDescriptor() = default;
  explicit ScanContextDescriptor(const DescriptorConfig &config);

  void Configure(const DescriptorConfig &config);
  ScanContextBuildResult Build(const PointCloudXYZI &cloud) const;

private:
  DescriptorConfig config_;
};

} // namespace fast_livo::submap

#endif
