// The command that stops a board, which its mux sends while the brake is engaged. No ROS node.
#pragma once

#include <optional>

#include "rover_msgs/msg/odrive_axis_command.hpp"
#include "rover_msgs/msg/stm32_board_command.hpp"

namespace rover_can_boards
{

// The stop of a board, from the commands that went out to it; a specialisation per message.
//
//   StopCommand<OdriveAxisCommand> stop;
//   stop.sent(*command);                // every command the mux forwards
//   if (const auto zero = stop.due()) {publisher->publish(*zero);}
template<typename Command>
class StopCommand;

// An STM32 board: duty 0 for both motors, always due.
template<>
class StopCommand<rover_msgs::msg::Stm32BoardCommand>
{
public:
  using Command = rover_msgs::msg::Stm32BoardCommand;

  void sent(const Command & /*command*/) {}
  std::optional<Command> due() const;
};

// An ODrive axis: velocity 0, due only while a velocity is the last thing the axis was told. After
// a position, a mode or an estop it would act on the axis, so nothing is due then. The same rule
// as at_start and cancels of input_vel in configs/can/boards.yaml.
template<>
class StopCommand<rover_msgs::msg::OdriveAxisCommand>
{
public:
  using Command = rover_msgs::msg::OdriveAxisCommand;

  void sent(const Command & command);
  std::optional<Command> due() const;

private:
  bool velocity_used_ = false;
};

}  // namespace rover_can_boards
