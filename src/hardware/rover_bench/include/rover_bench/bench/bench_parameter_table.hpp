// Which parameters of the bench node are live and which restart its parts, and the check of each.
// Needs rclcpp.
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_bench
{

// Live, applied at once: tick_period (0.005 to 0.05 s, below the shortest bench_hold of a mux),
// zero_frames, restart_delay, odrive.*, and the limits of every board: <board>.seconds and
// <board>.<box>.unit, .max, .default and .max_seconds. A lowered limit ends a run beyond it.
//
// Restart: the action, the service, every topic, command_depth, boards, <board>.message and
// <board>.boxes. Every run ends with its zeros first.
//
// A max below the default of its box, or a default beyond the max, is refused: change the default
// first to lower a max, the max first to raise a default.
//
// Example (inside the node's constructor, after BenchParameters):
//   const auto entries = BenchParameterTable::build(parameters.names(),
//     [this](const std::string & name) {return std::optional(get_parameter(name).as_double());});
class BenchParameterTable
{
public:
  // The number a parameter has now, empty when it has none.
  using Current = std::function<std::optional<double>(const std::string &)>;

  // One entry for each name. Throws std::invalid_argument naming a parameter that has no row.
  static std::vector<rover_can_bus::ParameterEntry> build(
    const std::vector<std::string> & names, const Current & current);
};

}  // namespace rover_bench
