#include "rover_can_boards/mux/stop_command.hpp"

#include <limits>
#include <optional>

#include "rover_can_boards/odrive/odrive_fields.hpp"

namespace rover_can_boards
{

using rover_msgs::msg::OdriveBoardCommand;
using rover_msgs::msg::Stm32BoardCommand;
using rover_msgs::msg::Stm32ServoBoardCommand;

std::optional<Stm32BoardCommand> StopCommand<Stm32BoardCommand>::due() const
{
  Stm32BoardCommand command;
  command.motor1.duty = 0.0;
  command.motor2.duty = 0.0;
  return command;
}

std::optional<Stm32ServoBoardCommand> StopCommand<Stm32ServoBoardCommand>::due() const
{
  Stm32ServoBoardCommand command;  // the servo is -1 by default: none, it holds
  command.motor1.duty = 0.0;
  command.motor2.duty = 0.0;
  return command;
}

void StopCommand<OdriveBoardCommand>::sent(const OdriveBoardCommand & command)
{
  const auto given = [&command](const char * name) {
      return OdriveFields::command_value(command, name).has_value();
    };
  // the order of the frames: a mode goes out before the velocity
  if (given("control_mode")) {
    velocity_used_ = false;
  }
  if (given("input_velocity")) {
    velocity_used_ = true;
  }
}

std::optional<OdriveBoardCommand> StopCommand<OdriveBoardCommand>::due() const
{
  if (!velocity_used_) {
    return std::nullopt;
  }
  OdriveBoardCommand command;
  command.input_velocity = 0.0;  // the integers are -1 by default: none
  return command;
}

}  // namespace rover_can_boards
