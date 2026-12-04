// What an arm command may do, before any frame is made: the e-stop and what follows it. No ROS. Times
// are seconds of a clock that never jumps.
#pragma once

namespace rover_actuators
{

struct GuardConfig
{
  bool obey_estop = true;  // false: the e-stop is not heard at all
  double estop_timeout = 0.0;  // s without an e-stop message that count as an e-stop, 0: off
};

enum class Verdict
{
  kSend,  // the command goes on
  kStop,  // the e-stop is on: send a stop instead (motor power zero, velocity zero)
};

class CommandGuard
{
public:
  // now: the start, from when a missing e-stop message is counted.
  explicit CommandGuard(const GuardConfig & config = {}, double now = 0.0)
  : config_(config), heard_(now) {}

  // mobility/estop said so, at now.
  void estop(bool engaged, double now);

  // Whether commands are replaced by a stop.
  bool stopped(double now) const;

  // The verdict on a command received at now. zero: it is a stop command.
  Verdict check(bool zero, double now);

private:
  GuardConfig config_;
  bool engaged_ = false;
  double heard_;  // when the last e-stop message came
};

}  // namespace rover_actuators
