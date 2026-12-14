// The gripper: its command frame (one motor and one servo), holding the servo while the motor is
// stopped, and (from rover_can_bus) whether it is streaming. No ROS. Times in s.
#pragma once

#include <optional>

#include "rover_actuators/shared/motor_command.hpp"
#include "rover_can_bus/codec/stream.hpp"

namespace rover_actuators
{

using rover_can_bus::codec::Stream;

struct GripperLayout
{
  FrameSpec frame;
  MotorFields motor;
  int pwm_max = 0;      // the PWM of a command of 1, from configs/boards/gripper.yaml
  codec::Field servo;
  int servo_min = 0;    // the servo value of a command of -1 (configs/boards/gripper.yaml)
  int servo_max = 0;    // and of 1; below servo_min when servo.invert
};

// The frame for a motor command and a servo command, both -1 to 1. nullopt when one is refused:
// nothing must be sent then.
//
// Example: the motor stopped and the servo in the middle (the safe frame):
//   const auto frame = gripper_command(layout, 0.0, 0.0);
std::optional<OutFrame> gripper_command(const GripperLayout & layout, double motor, double servo);

// After the commands stop for `after` s, a stop that keeps the servo where it was last commanded is
// due every `period` s.
//
// Example: call command() for every command and due() on every timer tick:
//   ServoHold hold(0.15, 0.1);
//   hold.command(0.5, now);
//   if (const auto servo = hold.due(now + 0.2)) {send_stop_with_servo(*servo);}
class ServoHold
{
public:
  explicit ServoHold(double after = 0.15, double period = 0.1)
  : after_(after), period_(period) {}
  void command(double servo, double now);
  // The servo command to send with the motor stopped, or nullopt when nothing is due.
  std::optional<double> due(double now);

private:
  double after_, period_;
  std::optional<double> servo_;
  double commanded_ = 0.0;
  std::optional<double> held_;  // when the last stop was due
};

}  // namespace rover_actuators
