#include "rover_actuators/gripper_logic.hpp"

namespace rover_actuators
{

void Stream::reading(double now)
{
  before_ = last_;
  last_ = now;
}

bool Stream::running(double now) const
{
  return before_ && now - *last_ <= timeout_ && *last_ - *before_ <= timeout_;
}

void ServoHold::command(double servo, double now)
{
  servo_ = servo;
  commanded_ = now;
  held_.reset();
}

std::optional<double> ServoHold::due(double now)
{
  if (!servo_ || now - commanded_ < after_ || (held_ && now - *held_ < period_)) {
    return std::nullopt;
  }
  held_ = now;
  return servo_;
}

}  // namespace rover_actuators
