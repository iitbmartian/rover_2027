// What the wheel boards send and are sent, and whether they answer the heartbeat. No ROS.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "rover_actuators/codec.hpp"
#include "rover_actuators/heartbeat_logic.hpp"

namespace rover_actuators
{

constexpr std::size_t kWheels = 4;
// the order of the arrays of rover_msgs/DriveCommand
constexpr std::array<const char *, kWheels> kWheelNames{"fr", "fl", "br", "bl"};

// Why one array pair of a drive command is refused, empty when it may be sent.
std::string refusal(
  const std::string & name, std::size_t directions, const std::vector<int32_t> & pwm,
  int32_t pwm_max);

}  // namespace rover_actuators
