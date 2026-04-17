#ifndef FAST_LIVO_RUNTIME_SYNC_DECISION_H_
#define FAST_LIVO_RUNTIME_SYNC_DECISION_H_

#include <algorithm>

namespace fast_livo::runtime
{

enum class SyncReadiness
{
  kReady = 0,
  kWaitForImu,
  kWaitForImage,
  kDropStaleImage,
};

struct OnlyLioSyncInputs
{
  bool imu_enabled = true;
  bool has_imu_data = false;
  double lidar_frame_end_time = 0.0;
  double newest_imu_time = 0.0;
};

inline SyncReadiness EvaluateOnlyLioSyncReadiness(const OnlyLioSyncInputs &inputs)
{
  if (!inputs.imu_enabled) return SyncReadiness::kReady;
  if (!inputs.has_imu_data) return SyncReadiness::kWaitForImu;
  if (inputs.newest_imu_time < inputs.lidar_frame_end_time) return SyncReadiness::kWaitForImu;
  return SyncReadiness::kReady;
}

struct LivoSyncInputs
{
  bool has_lidar_data = true;
  bool has_image_data = true;
  bool has_imu_data = true;
  bool use_startup_slack = false;
  double image_sync_slack = 0.0;
  double startup_image_sync_slack = 0.0;
  double last_lio_update_time = 0.0;
  double image_capture_time = 0.0;
  double newest_lidar_time = 0.0;
  double newest_imu_time = 0.0;
};

struct LivoSyncDecision
{
  SyncReadiness readiness = SyncReadiness::kReady;
  double active_image_sync_slack = 0.0;
  double stale_lag = 0.0;
  double adjusted_image_capture_time = 0.0;
  bool clamp_minor_lag = false;
};

inline LivoSyncDecision EvaluateLivoSyncDecision(const LivoSyncInputs &inputs)
{
  constexpr double kImageLagToleranceSec = 1.0e-5;

  LivoSyncDecision decision;
  decision.active_image_sync_slack = inputs.image_sync_slack;
  decision.adjusted_image_capture_time = inputs.image_capture_time;

  if (!inputs.has_lidar_data || !inputs.has_image_data)
  {
    decision.readiness = SyncReadiness::kWaitForImage;
    return decision;
  }

  if (!inputs.has_imu_data)
  {
    decision.readiness = SyncReadiness::kWaitForImu;
    return decision;
  }

  if (inputs.use_startup_slack && inputs.startup_image_sync_slack > decision.active_image_sync_slack)
  {
    decision.active_image_sync_slack = inputs.startup_image_sync_slack;
  }

  decision.stale_lag = inputs.last_lio_update_time - inputs.image_capture_time;
  if (decision.stale_lag > decision.active_image_sync_slack + kImageLagToleranceSec)
  {
    decision.readiness = SyncReadiness::kDropStaleImage;
    return decision;
  }

  if (decision.stale_lag > kImageLagToleranceSec)
  {
    decision.adjusted_image_capture_time = inputs.last_lio_update_time;
    decision.clamp_minor_lag = true;
  }

  if (decision.adjusted_image_capture_time > inputs.newest_lidar_time)
  {
    decision.readiness = SyncReadiness::kWaitForImage;
    return decision;
  }

  if (decision.adjusted_image_capture_time > inputs.newest_imu_time)
  {
    decision.readiness = SyncReadiness::kWaitForImu;
    return decision;
  }

  decision.readiness = SyncReadiness::kReady;
  return decision;
}

} // namespace fast_livo::runtime

#endif // FAST_LIVO_RUNTIME_SYNC_DECISION_H_
