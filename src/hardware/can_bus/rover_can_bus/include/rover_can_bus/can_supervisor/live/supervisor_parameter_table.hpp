// Which parameters of the supervisor node are live and which restart it, and the check of each.
// Needs rclcpp.
#pragma once

#include <vector>

#include "rover_can_bus/can_supervisor/supervisor_parameters.hpp"
#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_can_bus::supervisor
{

/// Live: period, status_rate, manager_timeout, state_timeout, confirm_timeout, command_timeout,
/// recover, recover_after, max_retries, collect_period, command_limit, interface_check,
/// controller_check, power_check, setup_command, flat_after, kernel_log, log_lines, log_window,
/// temperature_warn, rate_window, rate_fraction, latency_warn, beat_timeout, restart_window,
/// snapshot_frames, snapshot_window, snapshot_files, snapshot_holdoff, snapshot_notice,
/// doctor_wait, control_wait, control_answer and restart_delay. Every other declared parameter
/// restarts the node: the buses, the topic and service names, the request limits, the frame
/// depth, the switches board_details and recorder, log_dir, irq_priority and the buses, boards and
/// layouts of rover_configs.
/**
 * \code{.cpp}
 * // inside the node's constructor, after SupervisorParameters:
 * const auto entries = rover_can_bus::supervisor::SupervisorParameterTable::build(parameters_);
 * \endcode
 */
class SupervisorParameterTable
{
public:
  /// One entry for each name that `parameters` has declared.
  static std::vector<ParameterEntry> build(const SupervisorParameters & parameters);
};

}  // namespace rover_can_bus::supervisor
