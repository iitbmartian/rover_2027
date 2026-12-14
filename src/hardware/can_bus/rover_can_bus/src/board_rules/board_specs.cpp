#include "rover_can_bus/board_rules/board_specs.hpp"

#include <algorithm>

namespace rover_can_bus
{

std::string unknown_boards(
  const std::vector<DeviceSpec> & devices, const std::vector<std::string> & names)
{
  std::string out;
  for (const auto & name : names) {
    if (std::none_of(
        devices.begin(), devices.end(),
        [&name](const DeviceSpec & device) {return device.name == name;}))
    {
      out += (out.empty() ? "" : ",") + name;
    }
  }
  return out;
}

}  // namespace rover_can_bus
