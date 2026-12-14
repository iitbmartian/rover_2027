#include "rover_actuators/shared/command_guard.hpp"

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

Verdict CommandGuard::check(bool zero, std::optional<double> age, double now)
{
  if (stopped(now)) {
    need_zero();
    return Verdict::kStop;
  }
  if (!zero && age && config_.max_command_age > 0.0 && *age > config_.max_command_age) {
    return Verdict::kStale;  // what a stall left in the queue says nothing about the operator now
  }
  const bool paused =
    config_.pause_as_zero > 0.0 && command_ && now - *command_ > config_.pause_as_zero;
  if (zero || paused) {
    waiting_ = false;
  }
  command_ = now;
  return waiting_ ? Verdict::kWaitZero : Verdict::kSend;
}

}  // namespace rover_actuators
