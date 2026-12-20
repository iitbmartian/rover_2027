// Which parameters of the bench node are live and which restart its parts, and the check of each.
// Needs rclcpp.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_bench
{

// Live, applied at once: tick_period (0.005 to 0.05 s, below the shortest bench_hold of a mux),
// zero_frames, restart_delay and odrive.*. The Bench has no limit of duty or time to change.
//
// Restart: the action, the service, every topic, command_depth, boards, <board>.message and
// <board>.boxes. Every run ends with its zeros first.
//
// Example (inside the node's constructor, after BenchParameters):
//   const auto entries = BenchParameterTable::build(parameters.names());
class BenchParameterTable
{
public:
  // One entry for each name. Throws std::invalid_argument naming a parameter that has no row.
  static std::vector<rover_can_bus::ParameterEntry> build(const std::vector<std::string> & names);
};

}  // namespace rover_bench
