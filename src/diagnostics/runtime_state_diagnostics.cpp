#include "fast_livo/diagnostics/runtime_state_diagnostics.h"

#include "fast_livo/runtime/runtime_state.h"
#include <sstream>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>

namespace
{
diagnostic_msgs::msg::KeyValue MakeKeyValue(const std::string &key, const std::string &value)
{
  diagnostic_msgs::msg::KeyValue pair;
  pair.key = key;
  pair.value = value;
  return pair;
}

uint8_t RuntimeStateToDiagnosticLevel(const fast_livo::runtime::RuntimeState state)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  using fast_livo::runtime::RuntimeState;
  switch (state)
  {
  case RuntimeState::kTracking:
    return DiagnosticStatus::OK;
  case RuntimeState::kRecovering:
  case RuntimeState::kDegraded:
  case RuntimeState::kFrozen:
  case RuntimeState::kAligning:
    return DiagnosticStatus::WARN;
  case RuntimeState::kLost:
    return DiagnosticStatus::ERROR;
  case RuntimeState::kInit:
  default:
    return DiagnosticStatus::STALE;
  }
}
} // namespace

namespace fast_livo::diagnostics
{

diagnostic_msgs::msg::DiagnosticArray BuildRuntimeStateDiagnosticArray(
    const fast_livo::runtime::RuntimeStateSnapshot &snapshot,
    const rclcpp::Time &stamp,
    const std::string &node_name)
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = stamp;

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "fast_livo/runtime_state";
  status.hardware_id = node_name;
  status.level = RuntimeStateToDiagnosticLevel(snapshot.state);
  status.message = std::string(fast_livo::runtime::ToString(snapshot.state)) + ": " + snapshot.reason;

  status.values.reserve(20);
  status.values.push_back(MakeKeyValue("state", fast_livo::runtime::ToString(snapshot.state)));
  status.values.push_back(MakeKeyValue("reason", snapshot.reason));
  status.values.push_back(MakeKeyValue("effective_feature_num", std::to_string(snapshot.effective_feature_num)));
  status.values.push_back(MakeKeyValue("average_residual", std::to_string(snapshot.average_residual)));
  status.values.push_back(MakeKeyValue("consecutive_degraded_frames", std::to_string(snapshot.consecutive_degraded_frames)));
  status.values.push_back(MakeKeyValue("consecutive_frozen_frames", std::to_string(snapshot.consecutive_frozen_frames)));
  status.values.push_back(MakeKeyValue("consecutive_healthy_tracking_frames", std::to_string(snapshot.consecutive_healthy_tracking_frames)));
  status.values.push_back(MakeKeyValue("recovery_hold_remaining_frames", std::to_string(snapshot.recovery_hold_remaining_frames)));
  status.values.push_back(MakeKeyValue("lidar_contract_ready", snapshot.lidar_contract_ready ? "true" : "false"));
  status.values.push_back(MakeKeyValue("imu_contract_ready", snapshot.imu_contract_ready ? "true" : "false"));
  status.values.push_back(MakeKeyValue("lidar_contract_valid", snapshot.lidar_contract_valid ? "true" : "false"));
  status.values.push_back(MakeKeyValue("lidar_contract_monotonic", snapshot.lidar_contract_monotonic ? "true" : "false"));
  status.values.push_back(MakeKeyValue("imu_contract_valid", snapshot.imu_contract_valid ? "true" : "false"));
  status.values.push_back(MakeKeyValue("imu_contract_monotonic", snapshot.imu_contract_monotonic ? "true" : "false"));
  status.values.push_back(MakeKeyValue("imu_large_gap", snapshot.imu_large_gap ? "true" : "false"));
  status.values.push_back(MakeKeyValue("measurement_available", snapshot.measurement_available ? "true" : "false"));
  status.values.push_back(MakeKeyValue("measurement_reliable", snapshot.measurement_reliable ? "true" : "false"));
  status.values.push_back(MakeKeyValue("measurement_frozen", snapshot.measurement_frozen ? "true" : "false"));
  status.values.push_back(MakeKeyValue("severe_input_issue", snapshot.severe_input_issue ? "true" : "false"));

  array.status.push_back(status);
  return array;
}

std_msgs::msg::String BuildRuntimeStateSummaryMessage(
    const fast_livo::runtime::RuntimeStateSnapshot &snapshot)
{
  std_msgs::msg::String message;
  std::ostringstream stream;
  stream.setf(std::ios::fixed);
  stream.precision(6);
  stream << "state=" << fast_livo::runtime::ToString(snapshot.state)
         << " reason=" << snapshot.reason
         << " effective_feature_num=" << snapshot.effective_feature_num
         << " average_residual=" << snapshot.average_residual
         << " degraded_frames=" << snapshot.consecutive_degraded_frames
         << " frozen_frames=" << snapshot.consecutive_frozen_frames
         << " healthy_tracking_frames=" << snapshot.consecutive_healthy_tracking_frames
         << " recovery_hold_remaining=" << snapshot.recovery_hold_remaining_frames
         << " lidar_valid=" << (snapshot.lidar_contract_valid ? "true" : "false")
         << " lidar_monotonic=" << (snapshot.lidar_contract_monotonic ? "true" : "false")
         << " imu_valid=" << (snapshot.imu_contract_valid ? "true" : "false")
         << " imu_monotonic=" << (snapshot.imu_contract_monotonic ? "true" : "false")
         << " imu_large_gap=" << (snapshot.imu_large_gap ? "true" : "false")
         << " measurement_reliable=" << (snapshot.measurement_reliable ? "true" : "false")
         << " measurement_frozen=" << (snapshot.measurement_frozen ? "true" : "false")
         << " severe_input_issue=" << (snapshot.severe_input_issue ? "true" : "false");
  message.data = stream.str();
  return message;
}

} // namespace fast_livo::diagnostics
