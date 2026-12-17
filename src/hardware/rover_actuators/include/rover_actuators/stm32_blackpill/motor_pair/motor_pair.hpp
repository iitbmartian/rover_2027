// Two motors in one command frame, as the wrist and the link base have. No ROS.
#pragma once

#include <optional>

#include "rover_actuators/shared/motor_command.hpp"

namespace rover_actuators
{

struct MotorPairLayout
{
  FrameSpec frame;
  MotorFields first, second;
  int pwm_max = 0;  // the PWM of a command of 1, from configs/can/boards.yaml
};

// The frame for two commands of -1 to 1. nullopt when put_motor refuses one of them: nothing must
// be sent then.
//
// Example: both motors at full power, the second one backwards:
//   const auto frame = motor_pair_command(layout, 1.0, -1.0);
//   if (frame) {sender.send(*frame);}
std::optional<OutFrame> motor_pair_command(
  const MotorPairLayout & layout, double first, double second);

}  // namespace rover_actuators
