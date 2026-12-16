// The CanBusStats message of a driver, built from a copy of its counts.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rover_can_bus/can_bus/driver/driver_stats.hpp"
#include "rover_msgs/msg/can_bus_stats.hpp"

namespace rover_can_bus
{

// A board of the driver, by name and node id.
struct BoardName
{
  std::string name;
  uint8_t node_id = 0;
};

// Example (inside the node's stats timer):
//   auto msg = BusStatsMessage::build("can0", driver->stats(), adapter_lost("can0"), 0, boards);
//   msg.header.stamp = now();
//   publisher->publish(msg);
class BusStatsMessage
{
public:
  // boards: the boards of the driver in the order they are published; one without a count gives
  // zeros. error_level: the level of the driver's diagnostics, 0 ok, 1 warn, 2 error. refused is
  // the sum of every refusal of every board.
  static rover_msgs::msg::CanBusStats build(
    const std::string & bus, const DriverStats & stats, uint64_t adapter_lost,
    uint8_t error_level, const std::vector<BoardName> & boards);
};

}  // namespace rover_can_bus
