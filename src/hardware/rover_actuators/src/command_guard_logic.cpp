#include "rover_actuators/command_guard.hpp"

namespace rover_actuators
{

void CommandGuard::estop(bool engaged, double now)
{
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
  static_cast<void>(zero);
  return stopped(now) ? Verdict::kStop : Verdict::kSend;
}

}  // namespace rover_actuators
