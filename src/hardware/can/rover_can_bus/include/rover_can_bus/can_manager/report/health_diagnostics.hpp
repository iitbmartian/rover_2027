// The manager's diagnostics: one status for the bus and one for each board, made from the
// CanHealth message. Needs the message types, nothing is published here.
#pragma once

#include <cstdint>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rover_msgs/msg/can_health.hpp"

namespace rover_can_bus
{

// Example:
//   const auto array = HealthDiagnostics::build(health, get_name(), channel, replaced);
//   diagnostics->publish(array);
class HealthDiagnostics
{
public:
  // node_name and channel name the statuses. driver_replaced is the driver's count of commands that
  // a newer one took the place of.
  static diagnostic_msgs::msg::DiagnosticArray build(
    const rover_msgs::msg::CanHealth & health, const std::string & node_name,
    const std::string & channel, uint64_t driver_replaced);
};

}  // namespace rover_can_bus
