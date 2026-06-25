#ifndef FAST_LIVO_DUAL_EXPOSURE_METADATA_H_
#define FAST_LIVO_DUAL_EXPOSURE_METADATA_H_

#include <cstddef>
#include <memory>
#include <vector>

#include <utils/types.h>

namespace fast_livo::dual_exposure
{

enum class PointGroupLabel : int
{
  kOther = 0,
  kLowNear = 1,
  kHighFar = 2,
};

inline const char *ToString(const PointGroupLabel label)
{
  switch (label)
  {
  case PointGroupLabel::kLowNear:
    return "low_near";
  case PointGroupLabel::kHighFar:
    return "high_far";
  case PointGroupLabel::kOther:
    return "other";
  }
  return "other";
}

struct PointMeta
{
  int exposure_id = -1;
  int roi_index = -1;
  int group_label = static_cast<int>(PointGroupLabel::kOther);
  double timestamp_us = 0.0;
  double range = 0.0;
};

struct SplitCloudByMetadataResult
{
  bool metadata_valid = false;
  PointCloudXYZI::Ptr low_near;
  PointCloudXYZI::Ptr high_far;
  PointCloudXYZI::Ptr union_selected;
};

inline SplitCloudByMetadataResult SplitCloudByMetadata(const PointCloudXYZI::Ptr &cloud,
                                                       const std::vector<PointMeta> &metadata)
{
  SplitCloudByMetadataResult result;
  result.low_near.reset(new PointCloudXYZI());
  result.high_far.reset(new PointCloudXYZI());
  result.union_selected.reset(new PointCloudXYZI());
  if (!cloud || metadata.size() != cloud->points.size())
  {
    return result;
  }

  result.metadata_valid = true;
  result.low_near->reserve(cloud->points.size());
  result.high_far->reserve(cloud->points.size());
  result.union_selected->reserve(cloud->points.size());
  for (std::size_t i = 0; i < cloud->points.size(); ++i)
  {
    const auto label = static_cast<PointGroupLabel>(metadata[i].group_label);
    if (label == PointGroupLabel::kLowNear)
    {
      result.low_near->push_back(cloud->points[i]);
      result.union_selected->push_back(cloud->points[i]);
    }
    else if (label == PointGroupLabel::kHighFar)
    {
      result.high_far->push_back(cloud->points[i]);
      result.union_selected->push_back(cloud->points[i]);
    }
  }
  return result;
}

} // namespace fast_livo::dual_exposure

using DualExposurePointGroupLabel = fast_livo::dual_exposure::PointGroupLabel;
using DualExposurePointMeta = fast_livo::dual_exposure::PointMeta;
using DualExposureSplitCloudByMetadataResult = fast_livo::dual_exposure::SplitCloudByMetadataResult;

#endif // FAST_LIVO_DUAL_EXPOSURE_METADATA_H_
