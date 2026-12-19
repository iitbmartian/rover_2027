// The text of the status command: one line per board. No ROS, time passed in.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/can_manager/health/bus_monitor.hpp"

namespace rover_can_bus
{

// One line per board for the status command. wanted empty: all.
//
// Example:
//   const std::string text = board_lines(monitor, {"wrist"}, now);
//   // "wrist     healthy   rx 120 (30/s), tx 30 (8/s), heard 0.01 s ago, ..."
std::string board_lines(
  const BusMonitor & monitor, const std::vector<std::string> & wanted, double now);

}  // namespace rover_can_bus
