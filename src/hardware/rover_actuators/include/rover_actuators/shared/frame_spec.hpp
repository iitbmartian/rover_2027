// What the frames of an actuator node are made of: a frame's address and its data. No ROS.
#pragma once

#include <cstdint>

#include "rover_can_bus/codec/codec.hpp"

namespace rover_actuators
{

namespace codec = rover_can_bus::codec;

// One frame: of a board, of a message type, with this many bytes.
struct FrameSpec
{
  uint8_t node_id = 0;
  uint8_t type = 0;
  uint8_t length = 0;
};

struct OutFrame
{
  FrameSpec spec;
  codec::Data data{};
};

}  // namespace rover_actuators
