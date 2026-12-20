#include "rover_can_boards/stm32/stm32_fields.hpp"

#include <optional>
#include <string>
#include <vector>

namespace rover_can_boards
{

Stm32Fields::State Stm32Fields::blank_state()
{
  State state;
  state.motor1 = Stm32Motor::blank();
  state.motor2 = Stm32Motor::blank();
  return state;
}

const std::vector<std::string> & Stm32Fields::state_names()
{
  static const std::vector<std::string> names = [] {
      std::vector<std::string> found = Stm32Motor::names("motor1");
      const std::vector<std::string> second = Stm32Motor::names("motor2");
      found.insert(found.end(), second.begin(), second.end());
      return found;
    }();
  return names;
}

const std::vector<std::string> & Stm32Fields::command_names()
{
  static const std::vector<std::string> names = {"motor1.duty", "motor2.duty"};
  return names;
}

bool Stm32Fields::set_state(
  State & state, const std::string & name, double value, const Time & stamp)
{
  int number = 0;
  std::string field;
  if (!Stm32Motor::split(name, number, field)) {
    return false;
  }
  return Stm32Motor::set(number == 1 ? state.motor1 : state.motor2, field, value, stamp);
}

void Stm32Fields::label(State & state, const std::string & board, const Time & stamp)
{
  state.header.stamp = stamp;
  state.board = board;
}

std::optional<double> Stm32Fields::command_value(const Command & command, const std::string & name)
{
  if (name == "motor1.duty") {
    return Stm32Motor::duty(command.motor1);
  }
  if (name == "motor2.duty") {
    return Stm32Motor::duty(command.motor2);
  }
  return std::nullopt;
}

bool Stm32Fields::is_zero(const Command & command)
{
  return Stm32Motor::all_zero({Stm32Motor::duty(command.motor1), Stm32Motor::duty(command.motor2)});
}

}  // namespace rover_can_boards
