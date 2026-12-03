// Wrist, link base and gripper boards: commands -1..1 to direction and PWM bytes, readings back. No
// ROS.
#pragma once

#include <cstdint>
#include <optional>

#include "rover_actuators/codec.hpp"

namespace rover_actuators
{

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
  Data data{};
};

// Where one motor's direction and PWM go in a command frame.
struct MotorFields
{
  Field direction, pwm;
  int positive_direction = 1;  // the direction value of a positive command, 0 or 1
};

// The wrist and the link base: two motors in one frame.
struct MotorPairLayout
{
  FrameSpec frame;
  MotorFields first, second;
  int pwm_max = 255;  // the PWM of a command of 1
};

// The gripper: one motor and one servo.
struct GripperLayout
{
  FrameSpec frame;
  MotorFields motor;
  int pwm_max = 255;
  Field servo;
  int servo_min = 0;    // the servo value of a command of -1
  int servo_max = 255;  // and of 1; below servo_min reverses the servo
};

// A command -1..1 into the motor's two fields: |command| * pwm_max, and the direction value of its
// sign (0 for no PWM). False when it is not finite, outside -1..1 or does not fit.
bool put_motor(Data & data, const MotorFields & motor, int pwm_max, double command);

// nullopt when a command is refused by put_motor: nothing must be sent then.
std::optional<OutFrame> motor_pair_command(
  const MotorPairLayout & layout, double first, double second);
std::optional<OutFrame> gripper_command(const GripperLayout & layout, double motor, double servo);

// The fields of a received frame as whole numbers. nullopt when the frame is too short, or a value
// does not fit 0..max.
std::optional<Values> reading(
  const Message & message, const Data & data, int length, int32_t max);

}  // namespace rover_actuators
