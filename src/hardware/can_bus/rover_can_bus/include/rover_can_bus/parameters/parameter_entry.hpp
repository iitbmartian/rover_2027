// One row of the table that LiveParameters works from.
#pragma once

#include <functional>
#include <string>

#include "rclcpp/parameter_value.hpp"
#include "rover_can_bus/parameters/parameter_kind.hpp"

namespace rover_can_bus
{

// Returns the reason a value is refused, empty when it is accepted.
using ParameterCheck = std::function<std::string(const rclcpp::ParameterValue &)>;

// A parameter of a node: its name, how a change is taken and the check of a new value.
//
// Example:
//   ParameterEntry entry{"command_timeout", ParameterKind::kLive,
//     ParameterChecks::above_zero("command_timeout")};
struct ParameterEntry
{
  std::string name;
  ParameterKind kind{ParameterKind::kRestart};
  ParameterCheck check;
};

}  // namespace rover_can_bus
