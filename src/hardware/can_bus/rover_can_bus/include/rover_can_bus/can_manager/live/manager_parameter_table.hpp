// Which parameters of the manager node are live and which restart it, and the check of each. Needs
// rclcpp.
#pragma once

#include <vector>

#include "rover_can_bus/can_manager/manager_parameters.hpp"
#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_can_bus
{

// Live: heartbeat_timeout, silent_after, good_before_healthy, publish_rate, rate_period,
// poll_period, driver_timeout, control_timeout, restart_pause, reapply_period, log_max_bytes,
// log_files, log_warn_period, warn_period and restart_delay. Every other declared parameter
// restarts the node: the channel, the topic and service names, the depths, the listen options
// and the boards.
//
// Example (inside the node's constructor, after ManagerParameters):
//   const auto entries = ManagerParameterTable::build(parameters_);
class ManagerParameterTable
{
public:
  // One entry for each name that parameters has declared.
  static std::vector<ParameterEntry> build(const ManagerParameters & parameters);
};

}  // namespace rover_can_bus
