// Parameters shared by the node that reads the ODrives and the node that commands them.
#pragma once

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

#include "rover_can_bus/codec/board_params.hpp"
#include "rover_can_bus/codec/odrive.hpp"

namespace rover_can_bus::codec
{

// active_axes: which of 1 (shoulder) and 2 (elbow) are used.
inline std::array<bool, kAxes> active_axes_param(rclcpp::Node & node)
{
  const auto axes = node.declare_parameter<std::vector<int64_t>>("active_axes", {1, 2});
  std::array<bool, kAxes> active{};
  for (const int64_t axis : axes) {
    if (axis < 1 || axis > static_cast<int64_t>(kAxes)) {
      throw std::invalid_argument("active_axes must contain 1 and/or 2");
    }
    active[axis - 1] = true;
  }
  if (axes.empty()) {
    throw std::invalid_argument("active_axes must contain 1 and/or 2");
  }
  return active;
}

// devices: the board of each axis, in the topic patterns.
inline std::vector<std::string> axis_devices_param(rclcpp::Node & node)
{
  const auto devices =
    node.declare_parameter<std::vector<std::string>>("devices", {"shoulder", "elbow"});
  if (devices.size() != kAxes) {
    throw std::invalid_argument("parameter devices must name two boards");
  }
  return devices;
}

}  // namespace rover_can_bus::codec
