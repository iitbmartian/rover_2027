#include "rover_actuators/shared/motor_command.hpp"

#include <cmath>

namespace rover_actuators
{

bool is_command(double command)
{
  return std::isfinite(command) && std::abs(command) <= 1.0;
}

bool put_motor(codec::Data & data, const MotorFields & motor, int pwm_max, double command)
{
  if (!is_command(command)) {
    return false;
  }
  const double pwm = std::round(std::abs(command) * pwm_max);
  int direction = 0;
  if (pwm > 0.0) {
    direction = command > 0.0 ? motor.positive_direction : 1 - motor.positive_direction;
  }
  codec::Data out = data;
  if (!codec::encode(out, motor.direction, direction) || !codec::encode(out, motor.pwm, pwm)) {
    return false;
  }
  data = out;
  return true;
}

}  // namespace rover_actuators
