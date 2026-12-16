// What the node that reads the ODrives and the node that commands them both mean. No ROS.
#pragma once

#include <cstddef>
#include <cstdint>

namespace rover_can_bus::codec
{

constexpr std::size_t kAxes = 2;  // shoulder, elbow

// The numbers of an ODrive heartbeat.
struct AxisStatus
{
  uint32_t error = 0;
  uint32_t state = 0;
  uint32_t result = 0;
};

}  // namespace rover_can_bus::codec
