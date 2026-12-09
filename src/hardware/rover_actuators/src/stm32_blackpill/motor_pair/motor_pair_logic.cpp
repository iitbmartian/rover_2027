#include "rover_actuators/stm32_blackpill/motor_pair/motor_pair.hpp"

namespace rover_actuators
{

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

}  // namespace rover_actuators
