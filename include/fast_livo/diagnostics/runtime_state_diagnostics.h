#ifndef FAST_LIVO_DIAGNOSTICS_RUNTIME_STATE_DIAGNOSTICS_H_
#define FAST_LIVO_DIAGNOSTICS_RUNTIME_STATE_DIAGNOSTICS_H_

#include "fast_livo/runtime/runtime_state.h"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/time.hpp>
#include <string>
#include <std_msgs/msg/string.hpp>

namespace fast_livo::diagnostics
{

diagnostic_msgs::msg::DiagnosticArray BuildRuntimeStateDiagnosticArray(
    const fast_livo::runtime::RuntimeStateSnapshot &snapshot,
    const rclcpp::Time &stamp,
    const std::string &node_name);

std_msgs::msg::String BuildRuntimeStateSummaryMessage(
    const fast_livo::runtime::RuntimeStateSnapshot &snapshot);

} // namespace fast_livo::diagnostics

#endif
