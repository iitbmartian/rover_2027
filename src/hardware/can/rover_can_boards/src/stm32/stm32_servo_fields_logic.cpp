#include "rover_can_boards/stm32/stm32_servo_fields.hpp"

#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace rover_can_boards
{

Stm32ServoFields::State Stm32ServoFields::blank_state()
{
  State state;
  state.motor1 = Stm32Motor::blank();
  return state;
}

const std::vector<std::string> & Stm32ServoFields::state_names()
{
  static const std::vector<std::string> names = Stm32Motor::names("motor1");
  return names;
}

const std::vector<std::string> & Stm32ServoFields::command_names()
{
  static const std::vector<std::string> names = {"motor1.duty", "servo"};
  return names;
}

bool Stm32ServoFields::set_state(
  State & state, const std::string & name, double value, const Time & stamp)
{
  int number = 0;
  std::string field;
  if (!Stm32Motor::split(name, number, field) || number != 1) {
    return false;
  }
  return Stm32Motor::set(state.motor1, field, value, stamp);
}

void Stm32ServoFields::label(State & state, const std::string & board, const Time & stamp)
{
  state.header.stamp = stamp;
  state.board = board;
}

std::optional<double> Stm32ServoFields::command_value(
  const Command & command, const std::string & name)
{
  if (name == "motor1.duty") {
    return Stm32Motor::duty(command.motor1);
  }
  if (name == "servo" && !std::isnan(command.servo) && command.servo >= 0.0) {
    return command.servo;
  }
  return std::nullopt;
}

bool Stm32ServoFields::is_zero(const Command & command)
{
  return !command_value(command, "servo") &&
         Stm32Motor::all_zero({Stm32Motor::duty(command.motor1)});
}

}  // namespace rover_can_boards
