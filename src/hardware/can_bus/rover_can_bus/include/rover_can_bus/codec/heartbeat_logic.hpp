// The heartbeat of a board: it is sent two numbers and replies with their sum. No ROS.
#pragma once

#include <cstdint>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_bus::codec
{

// The sum as the board can put it into the reply field: an unsigned field keeps the low bytes, as
// the firmware's uint8 or uint16 sum does. Other field types hold the whole sum.
int64_t reply_sum(int64_t sum, const Field & reply);

}  // namespace rover_can_bus::codec
