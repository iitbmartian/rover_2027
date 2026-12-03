#include "rover_actuation/wheel_logic.hpp"

namespace rover_actuation
{

std::string refusal(
  const std::string & name, std::size_t directions, const std::vector<int32_t> & pwm,
  int32_t pwm_max)
{
  if (directions != kWheels || pwm.size() != kWheels) {
    return name + " needs four directions and four pwm values";
  }
  for (const int32_t value : pwm) {
    if (value < 0 || value > pwm_max) {
      return name + " pwm " + std::to_string(value) + " is outside 0.." + std::to_string(pwm_max);
    }
  }
  return "";
}

}  // namespace rover_actuation
