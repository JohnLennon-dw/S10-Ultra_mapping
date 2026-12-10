#ifndef FAST_LIVO_DESKEW_ROI_TIMING_H
#define FAST_LIVO_DESKEW_ROI_TIMING_H

#include "common_lib.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace fast_livo::deskew
{

struct RoiTimingSummary
{
  std::size_t point_count = 0;
  std::size_t group_count = 0;
  std::int64_t min_point_time_ns = 0;
  std::int64_t max_point_time_ns = 0;
  std::int64_t min_reference_offset_ns = 0;
  std::int64_t max_reference_offset_ns = 0;
};

std::int64_t SecondsToNanoseconds(double seconds);
double NanosecondsToSeconds(std::int64_t nanoseconds);

void RecomputeRoiSampleStarts(std::vector<RoiPointTiming> &timing);

bool ValidateRoiTiming(const std::vector<RoiPointTiming> &timing,
                       std::size_t expected_point_count,
                       std::string *reason);

RoiTimingSummary SummarizeRoiTiming(const std::vector<RoiPointTiming> &timing,
                                    std::int64_t reference_time_ns);

} // namespace fast_livo::deskew

#endif // FAST_LIVO_DESKEW_ROI_TIMING_H
