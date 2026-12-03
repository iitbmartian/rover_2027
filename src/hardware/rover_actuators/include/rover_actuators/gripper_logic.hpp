// What the gripper needs besides its frames: whether it is streaming, and holding the servo while the
// motor is stopped. No ROS. Times in s.
#pragma once

#include <optional>

namespace rover_actuators
{

// The board streams readings only after it was sent its start message. It counts as streaming while
// its last two readings are no further apart than the timeout and the newer one no older: a single
// answer to a sensor check is not a stream.
class Stream
{
public:
  explicit Stream(double timeout = 0.5)
  : timeout_(timeout) {}
  void reading(double now);
  bool running(double now) const;

private:
  double timeout_;
  std::optional<double> last_, before_;
};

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
