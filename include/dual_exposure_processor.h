#ifndef FAST_LIVO_DUAL_EXPOSURE_PROCESSOR_H_
#define FAST_LIVO_DUAL_EXPOSURE_PROCESSOR_H_

#include <cstddef>
#include <cstdint>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace fast_livo::dual_exposure
{

enum class DualExposureInputMode : std::uint8_t
{
  kDirectConcat = 0,
  kLowOnly,
  kHighOnly,
  kNearFarOnceFusionNoComp,
  kRoiCompOnceFusion,
  kProposedRoiSequential,
  kAdaptiveRoiSequentialCandidate3,
  kAdaptiveRoiSequentialCandidate4,
  kDualExposureLowDominant,
  // Legacy engineering mode kept for old experiments. It is not the paper
  // proposed method.
  kRealObservedApprox
};

const char *ToString(DualExposureInputMode mode);
DualExposureInputMode ParseInputMode(const std::string &mode_name, bool *recognized = nullptr);
bool IsSequentialUpdateMode(DualExposureInputMode mode);
bool IsAdaptiveSequentialUpdateMode(DualExposureInputMode mode);
bool IsLowDominantMode(DualExposureInputMode mode);

struct ProcessorConfig
{
  DualExposureInputMode mode = DualExposureInputMode::kDirectConcat;
  double near_far_threshold_m = 6.0;
  int low_exposure_id = 0;
  int high_exposure_id = 1;
  std::size_t min_low_points = 0;
  std::size_t min_high_points = 0;
  bool enable_roi_compensation = false;
  bool enable_sequential_update = false;
  std::string reference_time = "frame_start";
  bool debug_log = false;

  // Compatibility knobs for the old real_observed_approx preprocessing path.
  int legacy_main_group_count = 12;
  double legacy_range_threshold_m = 8.0;
};

struct PointAttributes
{
  int exposure_id = -1;
  int roi_index = -1;
  double range_sqr = 0.0;
  double point_time = 0.0;
};

struct ProcessorDiagnostics
{
  std::string requested_mode_name = "direct_concat";
  std::string effective_mode_name = "direct_concat";
  bool fallback_applied = false;
  bool fallback_to_direct_concat = false;
  std::string fallback_reason = "none";
  bool roi_compensation_enabled = false;
  bool sequential_update_enabled = false;
  std::string roi_compensation_policy = "none";
  std::string reference_time_policy = "none";
  double reference_time_us = 0.0;
  std::size_t compensated_point_count = 0;
  std::size_t low_near_compensated_count = 0;
  std::size_t high_far_compensated_count = 0;
  std::size_t roi_compensation_skipped_count = 0;
  std::string roi_compensation_skip_reason = "mode_without_roi_compensation";
  std::string deskew_audit_status = "not_requested";
  std::string double_deskew_guard_status = "not_applicable";
  double compensation_magnitude_mean_m = std::numeric_limits<double>::quiet_NaN();
  double compensation_magnitude_max_m = std::numeric_limits<double>::quiet_NaN();
  double compensation_magnitude_p95_m = std::numeric_limits<double>::quiet_NaN();
  double near_far_threshold_m = 6.0;

  std::size_t input_point_count = 0;
  std::size_t output_point_count = 0;
  std::size_t input_low_count = 0;
  std::size_t input_high_count = 0;
  std::size_t input_unknown_count = 0;
  std::size_t output_low_count = 0;
  std::size_t output_high_count = 0;
  std::size_t output_unknown_count = 0;
  std::size_t removed_by_mode_count = 0;
  std::size_t low_near_count = 0;
  std::size_t low_far_removed_count = 0;
  std::size_t high_far_count = 0;
  std::size_t high_near_removed_count = 0;
  bool low_dominant_enabled = false;
  bool high_state_update_allowed = true;
  bool high_map_supplement_enabled = false;
  std::string high_map_supplement_policy = "none";
  std::size_t timestamp_group_count = 0;
  std::size_t legacy_main_near_count = 0;
  std::size_t legacy_tail_far_count = 0;
  std::array<std::size_t, 12> roi_count_low_0_to_11{};
  std::array<std::size_t, 12> roi_count_high_0_to_11{};
  double range_mean_low_m = 0.0;
  double range_mean_high_m = 0.0;
};

struct SelectionResult
{
  std::vector<std::size_t> selected_indices;
  ProcessorDiagnostics diagnostics;
};

struct SequentialGateCandidateInput
{
  bool high_update_attempted = false;
  int high_effective_feature_num = 0;
  double low_average_residual = 0.0;
  double high_average_residual = 0.0;
  double high_delta_p_norm_m = 0.0;
  double high_delta_rot_deg = 0.0;
};

struct SequentialGateCandidateDecision
{
  bool candidate_1_feature_count = false;
  bool candidate_2_residual_ratio = false;
  bool candidate_3_combined = false;
  bool candidate_4_conservative = false;
};

struct AdaptiveSequentialGateDecision
{
  bool is_adaptive_mode = false;
  const char *gate_type = "none";
  bool gate_pass = false;
  const char *reject_reason = "not_adaptive";
};

inline bool SequentialResidualRatioPasses(const double high_average_residual,
                                          const double low_average_residual,
                                          const double multiplier)
{
  return std::isfinite(high_average_residual) &&
         std::isfinite(low_average_residual) &&
         std::isfinite(multiplier) &&
         multiplier > 0.0 &&
         low_average_residual > 1.0e-12 &&
         high_average_residual <= multiplier * low_average_residual;
}

inline SequentialGateCandidateDecision EvaluateSequentialGateCandidates(
    const SequentialGateCandidateInput &input)
{
  SequentialGateCandidateDecision decision;
  if (!input.high_update_attempted)
  {
    return decision;
  }

  const bool feature_300 = input.high_effective_feature_num >= 300;
  const bool feature_500 = input.high_effective_feature_num >= 500;
  const bool residual_1p5 =
      SequentialResidualRatioPasses(input.high_average_residual, input.low_average_residual, 1.5);
  const bool residual_1p2 =
      SequentialResidualRatioPasses(input.high_average_residual, input.low_average_residual, 1.2);
  const bool finite_delta = std::isfinite(input.high_delta_p_norm_m) &&
                            std::isfinite(input.high_delta_rot_deg);
  decision.candidate_1_feature_count = feature_300;
  decision.candidate_2_residual_ratio = residual_1p5;
  decision.candidate_3_combined = feature_300 && residual_1p5 && finite_delta &&
                                  input.high_delta_p_norm_m <= 0.03 &&
                                  input.high_delta_rot_deg <= 0.5;
  decision.candidate_4_conservative = feature_500 && residual_1p2 && finite_delta &&
                                      input.high_delta_p_norm_m <= 0.02 &&
                                      input.high_delta_rot_deg <= 0.3;
  return decision;
}

inline AdaptiveSequentialGateDecision EvaluateAdaptiveSequentialGate(
    const DualExposureInputMode mode,
    const SequentialGateCandidateInput &input)
{
  AdaptiveSequentialGateDecision decision;
  const auto candidates = EvaluateSequentialGateCandidates(input);
  if (mode == DualExposureInputMode::kAdaptiveRoiSequentialCandidate3)
  {
    decision.is_adaptive_mode = true;
    decision.gate_type = "candidate3";
    decision.gate_pass = candidates.candidate_3_combined;
  }
  else if (mode == DualExposureInputMode::kAdaptiveRoiSequentialCandidate4)
  {
    decision.is_adaptive_mode = true;
    decision.gate_type = "candidate4";
    decision.gate_pass = candidates.candidate_4_conservative;
  }
  else
  {
    return decision;
  }

  if (!input.high_update_attempted)
  {
    decision.reject_reason = "high_not_attempted";
  }
  else if (decision.gate_pass)
  {
    decision.reject_reason = "none";
  }
  else
  {
    decision.reject_reason = "adaptive_gate_rejected";
  }
  return decision;
}

class DualExposureProcessor
{
public:
  DualExposureProcessor() = default;
  explicit DualExposureProcessor(const ProcessorConfig &config);

  void setConfig(const ProcessorConfig &config);
  const ProcessorConfig &config() const;

  SelectionResult select(const std::vector<PointAttributes> &points) const;

private:
  ProcessorConfig config_;
};

} // namespace fast_livo::dual_exposure

using DualExposureInputMode = fast_livo::dual_exposure::DualExposureInputMode;
using DualExposureProcessor = fast_livo::dual_exposure::DualExposureProcessor;
using DualExposureProcessorConfig = fast_livo::dual_exposure::ProcessorConfig;
using DualExposureProcessorDiagnostics = fast_livo::dual_exposure::ProcessorDiagnostics;
using DualExposurePointAttributes = fast_livo::dual_exposure::PointAttributes;
using DualExposureSelectionResult = fast_livo::dual_exposure::SelectionResult;

#endif // FAST_LIVO_DUAL_EXPOSURE_PROCESSOR_H_
