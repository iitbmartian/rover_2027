#include "rover_actuators/command_guard.hpp"

namespace rover_actuators
{

void CommandGuard::estop(bool engaged, double now)
{
  static_cast<void>(now);
  engaged_ = engaged;
}

bool CommandGuard::stopped(double now) const
{
  static_cast<void>(now);
  return config_.obey_estop && engaged_;
}

Verdict CommandGuard::check(bool zero, double now)
{
  static_cast<void>(zero);
  return stopped(now) ? Verdict::kStop : Verdict::kSend;
}

}  // namespace rover_actuators
