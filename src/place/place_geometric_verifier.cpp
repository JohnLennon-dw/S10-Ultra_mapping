#include "fast_livo/place/place_geometric_verifier.h"

#include <cmath>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>

namespace fast_livo::place
{
namespace
{
Eigen::Matrix4d MakeYawRotation(const double yaw_deg)
{
  const double yaw_rad = yaw_deg * M_PI / 180.0;
  Eigen::Matrix4d rotation = Eigen::Matrix4d::Identity();
  rotation(0, 0) = std::cos(yaw_rad);
  rotation(0, 1) = -std::sin(yaw_rad);
  rotation(1, 0) = std::sin(yaw_rad);
  rotation(1, 1) = std::cos(yaw_rad);
  return rotation;
}
} // namespace

PlaceGeometricVerifier::PlaceGeometricVerifier(const VerificationConfig &config)
    : config_(config)
{
}

VerifiedPlaceCandidate PlaceGeometricVerifier::Verify(const VerificationEntry &query,
                                                      const PlaceCandidate &candidate,
                                                      const CandidateVerificationSubmap &candidate_submap) const
{
  VerifiedPlaceCandidate verified;
  verified.query_keyframe_id = query.keyframe_id;
  verified.candidate_keyframe_id = candidate.candidate_keyframe_id;
  verified.query_submap_id = query.submap_id;
  verified.candidate_submap_id = candidate.candidate_submap_id;
  verified.candidate_epoch_id = candidate.candidate_epoch_id;
  verified.anchor_keyframe_id = candidate_submap.anchor_keyframe_id;
  verified.query_stamp_sec = query.stamp.seconds();
  verified.candidate_stamp_sec = 0.0;
  verified.descriptor_score_raw = candidate.descriptor_score_raw;
  verified.score = candidate.score;
  verified.best_sector_shift = candidate.best_sector_shift;
  verified.yaw_hint_deg = candidate.yaw_hint_deg;
  verified.time_separation_sec = candidate.time_separation_sec;
  verified.travel_separation_m = candidate.travel_separation_m;

  if (!query.keyframe_cloud || query.keyframe_cloud->empty())
  {
    verified.verification_rejection_reason = VerificationRejectionReason::kMissingQueryCloud;
    return verified;
  }
  if (!candidate_submap.cloud || candidate_submap.cloud->empty())
  {
    verified.verification_rejection_reason = VerificationRejectionReason::kMissingCandidateSubmap;
    return verified;
  }
  if (candidate.descriptor_score_raw < config_.descriptor_min_score)
  {
    verified.verification_rejection_reason = VerificationRejectionReason::kDescriptorGate;
    return verified;
  }

  const Eigen::Matrix4d T_anchor_query_world = candidate_submap.T_w_anchor.inverse() * query.T_w_l;
  Eigen::Matrix4d T_anchor_query_seed = T_anchor_query_world;
  if (config_.use_yaw_hint_initialization)
  {
    T_anchor_query_seed.block<3, 3>(0, 0) =
        MakeYawRotation(-candidate.yaw_hint_deg).block<3, 3>(0, 0) * T_anchor_query_seed.block<3, 3>(0, 0);
  }

  pcl::IterativeClosestPoint<PointType, PointType> icp;
  icp.setMaxCorrespondenceDistance(config_.icp_max_correspondence_distance);
  icp.setMaximumIterations(config_.icp_max_iterations);
  icp.setTransformationEpsilon(config_.icp_transformation_epsilon);
  icp.setEuclideanFitnessEpsilon(config_.icp_euclidean_fitness_epsilon);
  icp.setInputSource(query.keyframe_cloud);
  icp.setInputTarget(candidate_submap.cloud);

  PointCloudXYZI aligned;
  icp.align(aligned, T_anchor_query_seed.cast<float>());
  if (!icp.hasConverged())
  {
    verified.verification_rejection_reason = VerificationRejectionReason::kIcpNotConverged;
    return verified;
  }

  const Eigen::Matrix4d T_anchor_query_verified = icp.getFinalTransformation().cast<double>();
  verified.fitness = icp.getFitnessScore();
  verified.rmse = std::sqrt(std::max(0.0, verified.fitness));

  const Eigen::Matrix4d T_correction = T_anchor_query_verified * T_anchor_query_world.inverse();
  verified.translation_correction_m = T_correction.block<3, 1>(0, 3).norm();
  verified.yaw_correction_deg = ComputeYawDegrees(T_correction);

  if (verified.fitness > config_.verification_max_fitness)
  {
    verified.verification_rejection_reason = VerificationRejectionReason::kFitness;
    return verified;
  }
  if (verified.rmse > config_.verification_max_rmse)
  {
    verified.verification_rejection_reason = VerificationRejectionReason::kRmse;
    return verified;
  }
  if (verified.translation_correction_m > config_.verification_max_translation_correction_m ||
      std::abs(verified.yaw_correction_deg) > config_.verification_max_yaw_correction_deg)
  {
    verified.verification_rejection_reason = VerificationRejectionReason::kCorrectionBound;
    return verified;
  }

  verified.verification_passed = true;
  verified.verification_rejection_reason = VerificationRejectionReason::kNone;
  verified.relocalization_seed_eligible =
      verified.verification_passed &&
      verified.descriptor_score_raw >= config_.relocalization_seed_min_descriptor_score &&
      verified.fitness <= config_.relocalization_seed_max_fitness &&
      verified.rmse <= config_.relocalization_seed_max_rmse &&
      verified.translation_correction_m <= config_.relocalization_seed_max_translation_correction_m &&
      std::abs(verified.yaw_correction_deg) <= config_.relocalization_seed_max_yaw_correction_deg;
  return verified;
}

double PlaceGeometricVerifier::ComputeYawDegrees(const Eigen::Matrix4d &transform)
{
  return std::atan2(transform(1, 0), transform(0, 0)) * 180.0 / M_PI;
}

} // namespace fast_livo::place
