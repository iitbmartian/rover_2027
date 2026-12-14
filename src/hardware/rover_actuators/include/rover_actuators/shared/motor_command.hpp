// What every motor board command is made of: a frame's address, and one motor's direction and PWM
// bytes from a command of -1 to 1. No ROS. The wrist, link base and gripper build on it.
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

// Where one motor's direction and PWM go in a command frame.
struct MotorFields
{
  codec::Field direction, pwm;
  int positive_direction = 1;  // the direction value of a positive command, 0 or 1
};

// True for a finite command of -1 to 1, the only kind that is sent.
bool is_command(double command);

// A command -1..1 into the motor's two fields: |command| * pwm_max, and the direction value of its
// sign (0 for no PWM). False when it is not finite, outside -1..1 or does not fit; data is then
// left as it was.
//
// Example: a wrist motor with direction at byte 0 and PWM at byte 1, command 0.5 and pwm_max 200:
//   codec::Data data{};
//   put_motor(data, MotorFields{{0, codec::Type::kUint8}, {1, codec::Type::kUint8}, 1}, 200, 0.5);
//   // data is {1, 100, 0, ...}
bool put_motor(codec::Data & data, const MotorFields & motor, int pwm_max, double command);

}  // namespace rover_actuators
