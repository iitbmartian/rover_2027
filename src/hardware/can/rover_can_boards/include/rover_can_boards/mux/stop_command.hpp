// The command that stops a board, which its mux sends while the brake is engaged. No ROS node.
#pragma once

#include <optional>

#include "rover_msgs/msg/odrive_board_command.hpp"
#include "rover_msgs/msg/stm32_board_command.hpp"
#include "rover_msgs/msg/stm32_servo_board_command.hpp"

namespace rover_can_boards
{

// The stop of a board, from the commands that went out to it; a specialisation per message.
//
//   StopCommand<OdriveBoardCommand> stop;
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

// An STM32 board with a servo: duty 0 for both motors and no servo position, so a stop leaves the
// servo holding where it is. Always due.
template<>
class StopCommand<rover_msgs::msg::Stm32ServoBoardCommand>
{
public:
  using Command = rover_msgs::msg::Stm32ServoBoardCommand;

  void sent(const Command & /*command*/) {}
  std::optional<Command> due() const;
};

// An ODrive axis: velocity 0, due only while a velocity or a position is the last thing the axis was
// told; after a position the velocity control mode goes out with it. After a mode change alone or a
// request for the idle state it would act on the axis, so nothing is due then. The same rule as
// at_start and cancels of input_vel in configs/can/boards.yaml.
template<>
class StopCommand<rover_msgs::msg::OdriveBoardCommand>
{
public:
  using Command = rover_msgs::msg::OdriveBoardCommand;

  void sent(const Command & command);
  std::optional<Command> due() const;

private:
  enum class Used {kNothing, kVelocity, kPosition};

  Used used_ = Used::kNothing;
};

}  // namespace rover_can_boards
