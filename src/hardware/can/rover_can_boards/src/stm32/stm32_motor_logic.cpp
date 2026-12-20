#include "rover_can_boards/stm32/stm32_motor.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace rover_can_boards
{

namespace
{

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

// 1 for a value other than 0, -1 for one that is not a number.
int8_t flag(double value)
{
  return std::isfinite(value) ? static_cast<int8_t>(value != 0.0 ? 1 : 0) : static_cast<int8_t>(-1);
}

}  // namespace

Stm32Motor::State Stm32Motor::blank()
{
  State motor;
  motor.current = kNan;
  motor.limit1 = -1;
  motor.limit2 = -1;
  motor.encoder.count = kNan;
  motor.encoder.range = kNan;
  motor.magnetic_encoder.count = kNan;
  motor.magnetic_encoder.range = kNan;
  motor.imu.gyro_rate = kNan;
  motor.board_time = kNan;
  motor.board_time_range = kNan;
  return motor;
}

bool Stm32Motor::set(State & motor, const std::string & field, double value, const Time & stamp)
{
  if (field == "limit1") {
    motor.limit1 = flag(value);
    return true;
  }
  if (field == "limit2") {
    motor.limit2 = flag(value);
    return true;
  }
  // a range is a property of its count: it takes no stamp
  if (field == "board_time_range") {
    motor.board_time_range = value;
    return true;
  }
  if (field == "encoder_range") {
    motor.encoder.range = value;
    return true;
  }
  if (field == "magnetic_encoder_range") {
    motor.magnetic_encoder.range = value;
    return true;
  }
  if (field == "current") {
    motor.current = value;
  } else if (field == "board_time") {
    motor.board_time = value;
  } else if (field == "encoder") {
    motor.encoder.count = value;
  } else if (field == "magnetic_encoder") {
    motor.magnetic_encoder.count = value;
  } else if (field == "imu.gyro_rate") {
    motor.imu.gyro_rate = value;
  } else {
    return false;
  }
  motor.stamp = stamp;
  return true;
}

std::vector<std::string> Stm32Motor::names(const std::string & prefix)
{
  std::vector<std::string> found;
  for (const char * field : {"current", "limit1", "limit2", "board_time", "board_time_range",
      "encoder", "encoder_range", "magnetic_encoder", "magnetic_encoder_range", "imu.gyro_rate"})
  {
    found.push_back(prefix + "." + field);
  }
  return found;
}

bool Stm32Motor::split(const std::string & name, int & number, std::string & field)
{
  if (name.size() < 8 || name.compare(0, 5, "motor") != 0 || name[6] != '.' ||
    (name[5] != '1' && name[5] != '2'))
  {
    return false;
  }
  number = name[5] - '0';
  field = name.substr(7);
  return true;
}

std::optional<double> Stm32Motor::duty(const Command & command)
{
  if (std::isnan(command.duty)) {
    return std::nullopt;
  }
  return command.duty;
}

bool Stm32Motor::all_zero(const std::vector<std::optional<double>> & duties)
{
  bool any = false;
  for (const auto & duty : duties) {
    if (duty) {
      any = true;
      if (*duty != 0.0) {
        return false;
      }
    }
  }
  return any;
}

}  // namespace rover_can_boards
