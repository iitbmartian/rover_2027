#include "rover_can_boards/mux/stop_command.hpp"

#include <limits>
#include <optional>

#include "rover_can_boards/odrive/odrive_fields.hpp"

namespace rover_can_boards
{

using rover_msgs::msg::OdriveBoardCommand;
using rover_msgs::msg::Stm32BoardCommand;
using rover_msgs::msg::Stm32ServoBoardCommand;

namespace
{

// CANSimple numbers of Set_Controller_Mode
constexpr int kVelocityControl = 2;
constexpr int kPassthrough = 1;

}  // namespace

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
  return command;
}

void StopCommand<OdriveBoardCommand>::sent(const OdriveBoardCommand & command)
{
  const auto given = [&command](const char * name) {
      return OdriveFields::command_value(command, name).has_value();
    };
  // the order of the frames: a mode goes out before the velocity or the position
  if (given("control_mode") || OdriveFields::is_rest(command)) {
    used_ = Used::kNothing;
  }
  if (OdriveFields::is_rest(command)) {
    return;  // an axis at rest has nothing to stop
  }
  if (given("input_velocity")) {
    used_ = Used::kVelocity;
  } else if (given("input_position")) {
    used_ = Used::kPosition;
  }
}

std::optional<OdriveBoardCommand> StopCommand<OdriveBoardCommand>::due() const
{
  if (used_ == Used::kNothing) {
    return std::nullopt;
  }
  OdriveBoardCommand command;
  command.input_velocity = 0.0;  // the integers and the gains are none by default
  if (used_ == Used::kPosition) {  // a velocity means nothing to a position controller
    command.control_mode = kVelocityControl;
    command.input_mode = kPassthrough;
  }
  return command;
}

}  // namespace rover_can_boards
