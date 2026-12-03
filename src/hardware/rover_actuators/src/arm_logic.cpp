#include "rover_actuators/arm_logic.hpp"

#include <cmath>

namespace rover_actuators
{
namespace
{

bool normalised(double command)
{
  return std::isfinite(command) && std::abs(command) <= 1.0;
}

}  // namespace

bool put_motor(Data & data, const MotorFields & motor, int pwm_max, double command)
{
  if (!normalised(command)) {
    return false;
  }
  const double pwm = std::round(std::abs(command) * pwm_max);
  int direction = 0;
  if (pwm > 0.0) {
    direction = command > 0.0 ? motor.positive_direction : 1 - motor.positive_direction;
  }
  Data out = data;
  if (!encode(out, motor.direction, direction) || !encode(out, motor.pwm, pwm)) {
    return false;
  }
  data = out;
  return true;
}

std::optional<OutFrame> motor_pair_command(
  const MotorPairLayout & layout, double first, double second)
{
  OutFrame out{layout.frame, {}};
  if (!put_motor(out.data, layout.first, layout.pwm_max, first) ||
    !put_motor(out.data, layout.second, layout.pwm_max, second))
  {
    return std::nullopt;
  }
  return out;
}

std::optional<OutFrame> gripper_command(const GripperLayout & layout, double motor, double servo)
{
  OutFrame out{layout.frame, {}};
  const double position =
    layout.servo_min + (servo + 1.0) / 2.0 * (layout.servo_max - layout.servo_min);
  if (!normalised(servo) || !put_motor(out.data, layout.motor, layout.pwm_max, motor) ||
    !encode(out.data, layout.servo, position))
  {
    return std::nullopt;
  }
  return out;
}

std::optional<Values> reading(const Message & message, const Data & data, int length, int32_t max)
{
  const auto values = read(message, data, length);
  if (!values) {
    return std::nullopt;
  }
  for (std::size_t i = 0; i < message.fields.size(); ++i) {
    if ((*values)[i] < 0 || (*values)[i] > max) {
      return std::nullopt;
    }
  }
  return values;
}

}  // namespace rover_actuators
