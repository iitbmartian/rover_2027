#include "rover_can_boards/mux/stop_command.hpp"

#include <limits>
#include <optional>

#include "rover_can_boards/odrive/odrive_fields.hpp"

namespace rover_can_boards
{

using rover_msgs::msg::OdriveAxisCommand;
using rover_msgs::msg::Stm32BoardCommand;

std::optional<Stm32BoardCommand> StopCommand<Stm32BoardCommand>::due() const
{
  Stm32BoardCommand command;  // its end stop fields are none by default
  command.motor1.duty = 0.0;
  command.motor2.duty = 0.0;
  return command;
}

void StopCommand<OdriveAxisCommand>::sent(const OdriveAxisCommand & command)
{
  const auto given = [&command](const char * name) {
      return OdriveFields::command_value(command, name).has_value();
    };
  // the order of the frames: an estop, a mode or a position goes out before the velocity
  if (given("estop") || given("control_mode") || given("input_position")) {
    velocity_used_ = false;
  }
  if (given("input_velocity") && !given("input_position")) {
    velocity_used_ = true;
  }
}

std::optional<OdriveAxisCommand> StopCommand<OdriveAxisCommand>::due() const
{
  if (!velocity_used_) {
    return std::nullopt;
  }
  OdriveAxisCommand command;
  command.estop = false;
  command.requested_state = command.control_mode = command.input_mode = -1;
  command.input_position = std::numeric_limits<double>::quiet_NaN();
  command.velocity_feedforward = std::numeric_limits<double>::quiet_NaN();
  command.input_velocity = 0.0;
  return command;
}

}  // namespace rover_can_boards
