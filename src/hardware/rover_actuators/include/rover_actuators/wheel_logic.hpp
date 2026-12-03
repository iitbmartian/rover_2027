// What the wheel boards send and are sent, and whether they answer the heartbeat. No ROS.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rover_can/codec/codec.hpp"
#include "rover_can/codec/heartbeat_logic.hpp"
#include "rover_can/codec/wheels.hpp"

namespace rover_actuators
{

using namespace rover_can::codec;  // NOLINT

// Why one array pair of a drive command is refused, empty when it may be sent.
std::string refusal(
  const std::string & name, std::size_t directions, const std::vector<int32_t> & pwm,
  int32_t pwm_max);

}  // namespace rover_actuators
