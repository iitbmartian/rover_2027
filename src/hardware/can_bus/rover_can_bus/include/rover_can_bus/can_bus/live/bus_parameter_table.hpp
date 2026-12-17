// Which parameters of the driver node are live and which restart it, and the check of each. Needs
// rclcpp.
#pragma once

#include <vector>

#include "rover_can_bus/can_bus/bus_parameters.hpp"
#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_can_bus
{

// Live: command_timeout, reconnect_period, silent_after, rx_timing, retry_pause, retry_for,
// safe_retry_every, report_every, receive_wait, link_wait, send_tick_min, send_tick_max,
// heartbeat_tick, warn_period, diagnostics_rate, restart_delay, stats_rate, trace.boards,
// trace.direction, trace.throttle, and the period and value_max of each class heartbeat. Every
// other declared parameter restarts the node.
//
// Example (inside the node's constructor, after BusParameters):
//   const auto entries = BusParameterTable::build(parameters_);
class BusParameterTable
{
public:
  // One entry for each name that parameters has declared. It keeps a pointer to parameters, which
  // has to outlive the entries.
  static std::vector<ParameterEntry> build(const BusParameters & parameters);
};

}  // namespace rover_can_bus
