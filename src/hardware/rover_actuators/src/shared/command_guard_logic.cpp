#include "rover_actuators/shared/command_guard.hpp"

namespace rover_actuators
{

void CommandGuard::brake(bool engaged)
{
  if (engaged) {
    need_zero();
  }
  engaged_ = engaged;
}

bool CommandGuard::stopped() const
{
  return config_.obey_brake && engaged_;
}

Verdict CommandGuard::check(bool zero, std::optional<double> age, double now)
{
  if (stopped()) {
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
