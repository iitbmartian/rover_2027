// What the parameters say about the messages, classes and boards of a bus. No ROS. Plain data, the
// checks are in BusMap.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace rover_can_bus
{

// class.<class>.<name>
//
// Example:
//   const MessageSpec drive{"drive_pwm", 8, "command", 2, {0, 0}, true};
struct MessageSpec
{
  std::string name;
  int64_t type{};
  std::string kind;           // command, event, stop
  int64_t length{};
  std::vector<int64_t> safe;  // empty: no safe frame
  bool at_start = true;  // unset in the class file: the safe frame is also sent at start
  std::vector<std::string> cancels = {};  // messages of the same class
};

// The messages a class of boards may be sent.
//
// Example:
//   const ClassSpec wheel{"wheel", {drive}};
struct ClassSpec
{
  std::string name;
  std::vector<MessageSpec> tx;
};

// device.<name>
//
// Example:
//   const DeviceSpec fr{"fr", 1, "wheel", 1};
struct DeviceSpec
{
  std::string name;
  int64_t node_id{};
  std::string board_class;
  int64_t tx_depth{};  // history of its tx topic
};

// Those of names that are no board of devices, comma separated. Empty when all are known.
//
// Example:
//   unknown_boards(devices, {"fr", "xx"});  // "xx"
std::string unknown_boards(
  const std::vector<DeviceSpec> & devices, const std::vector<std::string> & names);

}  // namespace rover_can_bus
