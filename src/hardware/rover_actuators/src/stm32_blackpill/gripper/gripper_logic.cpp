#include "rover_actuators/stm32_blackpill/gripper/gripper_logic.hpp"

namespace rover_actuators
{

std::optional<OutFrame> gripper_command(const GripperLayout & layout, double motor, double servo)
{
  OutFrame out{layout.frame, {}};
  const double position =
    layout.servo_min + (servo + 1.0) / 2.0 * (layout.servo_max - layout.servo_min);
  if (!is_command(servo) || !put_motor(out.data, layout.motor, layout.pwm_max, motor) ||
    !codec::encode(out.data, layout.servo, position))
  {
    return std::nullopt;
  }
  return out;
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
