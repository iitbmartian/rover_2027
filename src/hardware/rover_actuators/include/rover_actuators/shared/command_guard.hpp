// What an arm command may do, before any frame is made: the e-stop and what follows it. No ROS. Times
// are seconds of a clock that never jumps.
#pragma once

#include <optional>

namespace rover_actuators
{

struct GuardConfig
{
  bool obey_estop = true;  // false: the e-stop is not heard at all
  double estop_timeout = 0.0;  // s without an e-stop message that count as an e-stop, 0: off
  // After the start, an e-stop or a lost board, commands are refused until a zero command comes or,
  // with pause_as_zero above 0, two commands come more than pause_as_zero s apart: what is held
  // down then does not start the motion by itself. pause_as_zero 0: off, only a zero command ends
  // the wait. The first command after such an event is never let through by time alone.
  bool require_zero_after_stop = true;
  double pause_as_zero = 0.5;
  // A command stamped longer ago than this is refused, 0: off. A zero command is always obeyed.
  double max_command_age = 0.5;
};

enum class Verdict
{
  kSend,  // the command goes on
  kStop,  // the e-stop is on: send a stop instead (motor power zero, velocity zero)
  kWaitZero,  // refused: it needs a zero command (or a pause, when that is on) first
  kStale,  // refused: stamped too long ago
};

// Example: the guard of one actuator, asked about every command:
//   CommandGuard guard(GuardConfig{}, now);
//   guard.estop(false, now);                       // safety/estop said released
//   switch (guard.check(command_is_zero, age, now)) {
//     case Verdict::kSend: send(frame); break;
//     case Verdict::kStop: send(stop_frame); break;
//     default: ++refused;
//   }
class CommandGuard
{
public:
  // now: the start, from when a missing e-stop message is counted.
  explicit CommandGuard(const GuardConfig & config = {}, double now = 0.0)
  : config_(config), heard_(now), waiting_(config.require_zero_after_stop) {}

  // safety/estop said so, at now.
  void estop(bool engaged, double now);

  // Whether commands are replaced by a stop.
  bool stopped(double now) const;

  // The next command has to be a zero (or follow a pause): a board was lost.
  void need_zero()
  {
    waiting_ = config_.require_zero_after_stop;
    command_.reset();
  }

  // The verdict on a command received at now. zero: it is a stop command. age: s since its stamp,
  // none when it has no stamp (which is accepted).
  Verdict check(bool zero, std::optional<double> age, double now);

private:
  GuardConfig config_;
  bool engaged_ = false;
  double heard_;  // when the last e-stop message came
  std::optional<double> command_;  // when the last command came, none since a start or a stop
  bool waiting_;  // a zero command is needed first
};

}  // namespace rover_actuators
