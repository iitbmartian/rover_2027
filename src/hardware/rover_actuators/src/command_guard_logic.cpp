#include "rover_actuators/command_guard.hpp"

namespace rover_actuators
{

void CommandGuard::estop(bool engaged, double now)
{
  if (engaged || stopped(now)) {
    need_zero();  // also when a silent e-stop has just spoken again
  }
  engaged_ = engaged;
  heard_ = now;
}

bool CommandGuard::stopped(double now) const
{
  if (!config_.obey_estop) {
    return false;
  }
  return engaged_ || (config_.estop_timeout > 0.0 && now - heard_ > config_.estop_timeout);
}

Verdict CommandGuard::check(bool zero, double now)
{
  const double since = now - command_;
  command_ = now;
  if (stopped(now)) {
    need_zero();
    return Verdict::kStop;
  }
  if (zero || since > config_.pause_as_zero) {
    waiting_ = false;
  }
  return waiting_ ? Verdict::kWaitZero : Verdict::kSend;
}

}  // namespace rover_actuators
