#include "dual_exposure_processor.h"

#include <algorithm>
#include <cmath>
#include <cctype>

namespace fast_livo::dual_exposure
{

namespace
{

std::string normalizeModeName(std::string mode_name)
{
  std::transform(mode_name.begin(), mode_name.end(), mode_name.begin(), [](unsigned char c) {
    if (c == '-' || c == ' ') return '_';
    return static_cast<char>(std::tolower(c));
  });
  return mode_name;
}

void countOutputExposure(const PointAttributes &point,
                         const ProcessorConfig &config,
                         ProcessorDiagnostics &diagnostics)
{
  if (point.exposure_id == config.low_exposure_id)
  {
    ++diagnostics.output_low_count;
  }
  else if (point.exposure_id == config.high_exposure_id)
  {
    ++diagnostics.output_high_count;
  }
  else
  {
    ++diagnostics.output_unknown_count;
  }
}

void pushSelected(const std::size_t index,
                  const std::vector<PointAttributes> &points,
                  const ProcessorConfig &config,
                  SelectionResult &result)
{
  result.selected_indices.push_back(index);
  countOutputExposure(points[index], config, result.diagnostics);
}

int highExposureLocalRoiIndex(const int roi_index, const ProcessorConfig &config)
{
  if (roi_index < 0) return -1;
  if (roi_index < 12) return roi_index;
  const int main_group_count = config.legacy_main_group_count > 0 ? config.legacy_main_group_count : 12;
  const int shifted_roi_index = roi_index - main_group_count;
  return shifted_roi_index >= 0 && shifted_roi_index < 12 ? shifted_roi_index : -1;
}

} // namespace

const char *ToString(const DualExposureInputMode mode)
{
  switch (mode)
  {
  case DualExposureInputMode::kDirectConcat:
    return "direct_concat";
  case DualExposureInputMode::kLowOnly:
    return "low_only";
  case DualExposureInputMode::kHighOnly:
    return "high_only";
  case DualExposureInputMode::kNearFarOnceFusionNoComp:
    return "near_far_once_fusion_no_comp";
  case DualExposureInputMode::kRoiCompOnceFusion:
    return "roi_comp_once_fusion";
  case DualExposureInputMode::kProposedRoiSequential:
    return "proposed_roi_sequential";
  case DualExposureInputMode::kAdaptiveRoiSequentialCandidate3:
    return "adaptive_roi_sequential_candidate3";
  case DualExposureInputMode::kAdaptiveRoiSequentialCandidate4:
    return "adaptive_roi_sequential_candidate4";
  case DualExposureInputMode::kDualExposureLowDominant:
    return "dual_exposure_low_dominant";
  case DualExposureInputMode::kRealObservedApprox:
    return "real_observed_approx";
  }
  return "direct_concat";
}

DualExposureInputMode ParseInputMode(const std::string &mode_name, bool *recognized)
{
  const std::string normalized = normalizeModeName(mode_name);
  if (recognized != nullptr) *recognized = true;
  if (normalized.empty() || normalized == "direct_concat")
  {
    return DualExposureInputMode::kDirectConcat;
  }
  if (normalized == "low_only")
  {
    return DualExposureInputMode::kLowOnly;
  }
  if (normalized == "high_only")
  {
    return DualExposureInputMode::kHighOnly;
  }
  if (normalized == "near_far_once_fusion_no_comp" || normalized == "near_far_once_fusion" ||
      normalized == "near_far")
  {
    return DualExposureInputMode::kNearFarOnceFusionNoComp;
  }
  if (normalized == "roi_comp_once_fusion" || normalized == "once_fusion")
  {
    return DualExposureInputMode::kRoiCompOnceFusion;
  }
  if (normalized == "proposed_roi_sequential" || normalized == "proposed" || normalized == "sequential")
  {
    return DualExposureInputMode::kProposedRoiSequential;
  }
  if (normalized == "adaptive_roi_sequential_candidate3" ||
      normalized == "adaptive_roi_seq_c3" ||
      normalized == "adaptive_candidate3" ||
      normalized == "adaptive_c3")
  {
    return DualExposureInputMode::kAdaptiveRoiSequentialCandidate3;
  }
  if (normalized == "adaptive_roi_sequential_candidate4" ||
      normalized == "adaptive_roi_seq_c4" ||
      normalized == "adaptive_candidate4" ||
      normalized == "adaptive_c4")
  {
    return DualExposureInputMode::kAdaptiveRoiSequentialCandidate4;
  }
  if (normalized == "dual_exposure_low_dominant" ||
      normalized == "low_primary_high_optional" ||
      normalized == "low_dominant_map_supplement")
  {
    return DualExposureInputMode::kDualExposureLowDominant;
  }
  if (normalized == "real_observed_approx")
  {
    return DualExposureInputMode::kRealObservedApprox;
  }

  if (recognized != nullptr) *recognized = false;
  return DualExposureInputMode::kDirectConcat;
}

bool IsSequentialUpdateMode(const DualExposureInputMode mode)
{
  return mode == DualExposureInputMode::kProposedRoiSequential ||
         mode == DualExposureInputMode::kAdaptiveRoiSequentialCandidate3 ||
         mode == DualExposureInputMode::kAdaptiveRoiSequentialCandidate4;
}

bool IsAdaptiveSequentialUpdateMode(const DualExposureInputMode mode)
{
  return mode == DualExposureInputMode::kAdaptiveRoiSequentialCandidate3 ||
         mode == DualExposureInputMode::kAdaptiveRoiSequentialCandidate4;
}

bool IsLowDominantMode(const DualExposureInputMode mode)
{
  return mode == DualExposureInputMode::kDualExposureLowDominant;
}

DualExposureProcessor::DualExposureProcessor(const ProcessorConfig &config) : config_(config) {}

void DualExposureProcessor::setConfig(const ProcessorConfig &config)
{
  config_ = config;
}

const ProcessorConfig &DualExposureProcessor::config() const
{
  return config_;
}

SelectionResult DualExposureProcessor::select(const std::vector<PointAttributes> &points) const
{
  SelectionResult result;
  result.selected_indices.reserve(points.size());
  result.diagnostics.requested_mode_name = ToString(config_.mode);
  result.diagnostics.effective_mode_name = ToString(config_.mode);
  result.diagnostics.roi_compensation_enabled =
      config_.enable_roi_compensation || config_.mode == DualExposureInputMode::kRoiCompOnceFusion;
  result.diagnostics.sequential_update_enabled = config_.enable_sequential_update;
  result.diagnostics.near_far_threshold_m = config_.near_far_threshold_m;
  result.diagnostics.input_point_count = points.size();
  if (config_.mode == DualExposureInputMode::kRoiCompOnceFusion)
  {
    result.diagnostics.roi_compensation_policy = "use_existing_lio_undistort";
    result.diagnostics.reference_time_policy = "frame_end_existing_lio_undistort";
    result.diagnostics.roi_compensation_skip_reason = "none";
    result.diagnostics.deskew_audit_status = "passed_existing_per_point_undistort";
    result.diagnostics.double_deskew_guard_status = "passed_no_preprocess_coordinate_compensation";
  }
  if (IsSequentialUpdateMode(config_.mode))
  {
    result.diagnostics.sequential_update_enabled = true;
    result.diagnostics.roi_compensation_enabled = true;
    result.diagnostics.roi_compensation_policy = "use_existing_lio_undistort";
    result.diagnostics.reference_time_policy = "frame_end_existing_lio_undistort";
    result.diagnostics.roi_compensation_skip_reason = "none";
    result.diagnostics.deskew_audit_status = "passed_existing_per_point_undistort";
    result.diagnostics.double_deskew_guard_status = "passed_no_preprocess_coordinate_compensation";
  }
  if (IsLowDominantMode(config_.mode))
  {
    result.diagnostics.low_dominant_enabled = true;
    result.diagnostics.sequential_update_enabled = false;
    result.diagnostics.high_state_update_allowed = false;
    result.diagnostics.high_map_supplement_enabled = true;
    result.diagnostics.high_map_supplement_policy = "output_only_not_active_voxel_map";
    result.diagnostics.roi_compensation_enabled = true;
    result.diagnostics.roi_compensation_policy = "use_existing_lio_undistort";
    result.diagnostics.reference_time_policy = "frame_end_existing_lio_undistort";
    result.diagnostics.roi_compensation_skip_reason = "none";
    result.diagnostics.deskew_audit_status = "passed_existing_per_point_undistort";
    result.diagnostics.double_deskew_guard_status = "passed_no_preprocess_coordinate_compensation";
  }

  const double near_far_threshold_sqr =
      config_.near_far_threshold_m > 0.0 ? config_.near_far_threshold_m * config_.near_far_threshold_m : 0.0;
  double low_range_sum_m = 0.0;
  double high_range_sum_m = 0.0;
  std::size_t low_range_count = 0;
  std::size_t high_range_count = 0;
  for (const auto &point : points)
  {
    if (point.exposure_id == config_.low_exposure_id)
    {
      ++result.diagnostics.input_low_count;
      if (point.roi_index >= 0 && point.roi_index < static_cast<int>(result.diagnostics.roi_count_low_0_to_11.size()))
      {
        ++result.diagnostics.roi_count_low_0_to_11[static_cast<std::size_t>(point.roi_index)];
      }
      if (std::isfinite(point.range_sqr) && point.range_sqr >= 0.0)
      {
        low_range_sum_m += std::sqrt(point.range_sqr);
        ++low_range_count;
      }
      if (near_far_threshold_sqr <= 0.0 || point.range_sqr <= near_far_threshold_sqr)
      {
        ++result.diagnostics.low_near_count;
      }
      else
      {
        ++result.diagnostics.low_far_removed_count;
      }
    }
    else if (point.exposure_id == config_.high_exposure_id)
    {
      ++result.diagnostics.input_high_count;
      if (point.roi_index >= 0 && point.roi_index < static_cast<int>(result.diagnostics.roi_count_high_0_to_11.size()))
      {
        ++result.diagnostics.roi_count_high_0_to_11[static_cast<std::size_t>(point.roi_index)];
      }
      else
      {
        const int local_high_roi = highExposureLocalRoiIndex(point.roi_index, config_);
        if (local_high_roi >= 0)
        {
          ++result.diagnostics.roi_count_high_0_to_11[static_cast<std::size_t>(local_high_roi)];
        }
      }
      if (std::isfinite(point.range_sqr) && point.range_sqr >= 0.0)
      {
        high_range_sum_m += std::sqrt(point.range_sqr);
        ++high_range_count;
      }
      if (near_far_threshold_sqr <= 0.0 || point.range_sqr > near_far_threshold_sqr)
      {
        ++result.diagnostics.high_far_count;
      }
      else
      {
        ++result.diagnostics.high_near_removed_count;
      }
    }
    else
    {
      ++result.diagnostics.input_unknown_count;
    }
  }
  if (low_range_count > 0)
  {
    result.diagnostics.range_mean_low_m = low_range_sum_m / static_cast<double>(low_range_count);
  }
  if (high_range_count > 0)
  {
    result.diagnostics.range_mean_high_m = high_range_sum_m / static_cast<double>(high_range_count);
  }

  auto select_all_as_direct_concat = [&]() {
    result.diagnostics.effective_mode_name = ToString(DualExposureInputMode::kDirectConcat);
    for (std::size_t i = 0; i < points.size(); ++i)
    {
      pushSelected(i, points, config_, result);
    }
  };
  auto is_low_near = [&](const PointAttributes &point) {
    return point.exposure_id == config_.low_exposure_id &&
           (near_far_threshold_sqr <= 0.0 || point.range_sqr <= near_far_threshold_sqr);
  };
  auto is_high_far = [&](const PointAttributes &point) {
    return point.exposure_id == config_.high_exposure_id &&
           (near_far_threshold_sqr <= 0.0 || point.range_sqr > near_far_threshold_sqr);
  };
  auto select_low_near = [&]() {
    for (std::size_t i = 0; i < points.size(); ++i)
    {
      if (is_low_near(points[i]))
      {
        pushSelected(i, points, config_, result);
      }
    }
  };
  auto select_high_far = [&]() {
    for (std::size_t i = 0; i < points.size(); ++i)
    {
      if (is_high_far(points[i]))
      {
        pushSelected(i, points, config_, result);
      }
    }
  };
  auto select_near_far_once_fusion = [&](const bool roi_compensation_mode) {
    if (result.diagnostics.low_near_count < config_.min_low_points)
    {
      result.diagnostics.fallback_applied = true;
      result.diagnostics.fallback_to_direct_concat = true;
      result.diagnostics.fallback_reason =
          roi_compensation_mode ? "low_near_below_min_direct_concat_roi_comp" : "low_near_below_min_direct_concat";
      select_all_as_direct_concat();
    }
    else if (result.diagnostics.high_far_count < config_.min_high_points)
    {
      result.diagnostics.fallback_applied = true;
      result.diagnostics.fallback_reason =
          roi_compensation_mode ? "high_far_below_min_use_low_near_roi_comp" : "high_far_below_min_use_low_near";
      result.diagnostics.effective_mode_name =
          roi_compensation_mode ? "roi_comp_low_near_fallback" : "near_far_low_near_fallback";
      select_low_near();
    }
    else
    {
      select_low_near();
      select_high_far();
    }
    if (roi_compensation_mode && !result.diagnostics.fallback_to_direct_concat)
    {
      result.diagnostics.compensated_point_count = result.selected_indices.size();
      result.diagnostics.low_near_compensated_count = result.diagnostics.output_low_count;
      result.diagnostics.high_far_compensated_count = result.diagnostics.output_high_count;
    }
  };

  switch (config_.mode)
  {
  case DualExposureInputMode::kDirectConcat:
    select_all_as_direct_concat();
    break;

  case DualExposureInputMode::kLowOnly:
    for (std::size_t i = 0; i < points.size(); ++i)
    {
      if (points[i].exposure_id == config_.low_exposure_id)
      {
        pushSelected(i, points, config_, result);
      }
    }
    break;

  case DualExposureInputMode::kHighOnly:
    for (std::size_t i = 0; i < points.size(); ++i)
    {
      if (points[i].exposure_id == config_.high_exposure_id)
      {
        pushSelected(i, points, config_, result);
      }
    }
    break;

  case DualExposureInputMode::kNearFarOnceFusionNoComp:
    select_near_far_once_fusion(false);
    break;

  case DualExposureInputMode::kRealObservedApprox:
  {
    std::vector<double> timestamp_groups;
    timestamp_groups.reserve(points.size());
    for (const auto &point : points)
    {
      timestamp_groups.push_back(point.point_time);
    }
    std::sort(timestamp_groups.begin(), timestamp_groups.end());
    timestamp_groups.erase(std::unique(timestamp_groups.begin(), timestamp_groups.end()), timestamp_groups.end());
    result.diagnostics.timestamp_group_count = timestamp_groups.size();

    const int main_group_count = config_.legacy_main_group_count > 0 ? config_.legacy_main_group_count : 12;
    const double threshold_m = config_.legacy_range_threshold_m > 0.0 ? config_.legacy_range_threshold_m : 8.0;
    const double threshold_sqr = threshold_m * threshold_m;
    for (std::size_t i = 0; i < points.size(); ++i)
    {
      const auto it = std::lower_bound(timestamp_groups.begin(), timestamp_groups.end(), points[i].point_time);
      const int timestamp_group_index = static_cast<int>(std::distance(timestamp_groups.begin(), it));
      const bool is_main_group = timestamp_group_index >= 0 && timestamp_group_index < main_group_count;
      const bool is_tail_group = timestamp_group_index >= main_group_count;
      const bool is_near = points[i].range_sqr <= threshold_sqr;
      const bool is_far = points[i].range_sqr >= threshold_sqr;
      if (is_main_group && is_near)
      {
        ++result.diagnostics.legacy_main_near_count;
        pushSelected(i, points, config_, result);
      }
      else if (is_tail_group && is_far)
      {
        ++result.diagnostics.legacy_tail_far_count;
        pushSelected(i, points, config_, result);
      }
    }
    break;
  }

  case DualExposureInputMode::kRoiCompOnceFusion:
    select_near_far_once_fusion(true);
    break;

	  case DualExposureInputMode::kProposedRoiSequential:
	  case DualExposureInputMode::kAdaptiveRoiSequentialCandidate3:
	  case DualExposureInputMode::kAdaptiveRoiSequentialCandidate4:
	    if (result.diagnostics.low_near_count < config_.min_low_points)
	    {
	      result.diagnostics.fallback_applied = true;
	      result.diagnostics.fallback_to_direct_concat = true;
	      result.diagnostics.fallback_reason =
            IsAdaptiveSequentialUpdateMode(config_.mode)
                ? "adaptive_low_near_below_min_direct_concat"
                : "seq_low_near_below_min_direct_concat";
	      select_all_as_direct_concat();
	    }
	    else if (result.diagnostics.high_far_count < config_.min_high_points)
	    {
	      result.diagnostics.fallback_applied = true;
	      result.diagnostics.fallback_reason =
            IsAdaptiveSequentialUpdateMode(config_.mode)
                ? "adaptive_high_far_below_min_low_only"
                : "seq_high_far_below_min_low_update_only";
	      result.diagnostics.effective_mode_name =
            IsAdaptiveSequentialUpdateMode(config_.mode)
                ? std::string(ToString(config_.mode)) + "_low_only"
                : "proposed_roi_sequential_low_only";
	      select_low_near();
	    }
	    else
	    {
	      select_low_near();
	      select_high_far();
	    }
	    result.diagnostics.compensated_point_count = result.selected_indices.size();
	    result.diagnostics.low_near_compensated_count = result.diagnostics.output_low_count;
	    result.diagnostics.high_far_compensated_count = result.diagnostics.output_high_count;
	    break;

  case DualExposureInputMode::kDualExposureLowDominant:
    if (result.diagnostics.low_near_count < config_.min_low_points)
    {
      result.diagnostics.fallback_applied = true;
      result.diagnostics.fallback_to_direct_concat = true;
      result.diagnostics.fallback_reason = "low_dominant_low_near_below_min";
      select_all_as_direct_concat();
    }
    else
    {
      // Keep the low-near active-state group plus high-far supplement
      // candidates.  The LIO handler decides whether high_far is available
      // for output-only supplementation; it is never a mandatory state update.
      select_low_near();
      select_high_far();
      if (result.diagnostics.high_far_count < config_.min_high_points)
      {
        result.diagnostics.fallback_applied = true;
        result.diagnostics.fallback_reason = "high_supplement_insufficient";
      }
    }
    result.diagnostics.compensated_point_count = result.selected_indices.size();
    result.diagnostics.low_near_compensated_count = result.diagnostics.output_low_count;
    result.diagnostics.high_far_compensated_count = result.diagnostics.output_high_count;
    break;
  }

  result.diagnostics.output_point_count = result.selected_indices.size();
  result.diagnostics.removed_by_mode_count =
      result.diagnostics.input_point_count >= result.diagnostics.output_point_count
          ? result.diagnostics.input_point_count - result.diagnostics.output_point_count
          : 0;
  return result;
}

} // namespace fast_livo::dual_exposure
