// What the gripper needs besides its frames: holding the servo while the motor is stopped, and (from
// rover_can) whether it is streaming. No ROS. Times in s.
#pragma once

#include <optional>

#include "rover_can/codec/stream.hpp"

namespace rover_actuators
{

using rover_can::codec::Stream;

// After the commands stop for `after` s, a stop that keeps the servo where it was last commanded is
// due every `period` s.
class ServoHold
{
public:
  ServoHold(double after = 0.15, double period = 0.1)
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
