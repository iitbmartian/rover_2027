// Which parameters of a command mux are live and which restart its parts, and the check of each.
// Needs rclcpp.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_can_boards
{

// Live, applied at once: bench_hold (0.1 to 10 s, above the longest tick_period of the Bench, so a
// run is never handed back between two of its commands), check_period (0.005 to 1 s) and
// restart_delay. Restart: board, every topic name and command_depth.
//
// Example (inside the node's constructor, after MuxParameters):
//   const auto entries = MuxParameterTable::build(parameters.names());
class MuxParameterTable
{
public:
  // One entry for each name. Throws std::invalid_argument naming a parameter that has no row.
  static std::vector<rover_can_bus::ParameterEntry> build(const std::vector<std::string> & names);
};

}  // namespace rover_can_boards
