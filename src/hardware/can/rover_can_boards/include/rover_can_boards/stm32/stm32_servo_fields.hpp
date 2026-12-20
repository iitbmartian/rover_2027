// The one table of the fields of Stm32ServoBoardState and Stm32ServoBoardCommand by name, such as
// motor1.encoder or servo. The motor is Stm32Motor's, as in Stm32Fields.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "rover_can_boards/stm32/stm32_motor.hpp"
#include "rover_msgs/msg/stm32_servo_board_command.hpp"
#include "rover_msgs/msg/stm32_servo_board_state.hpp"

namespace rover_can_boards
{

// For the board with one motor and a servo, class stm32_servo. The board does not report the servo.
//
// Example:
//   Stm32ServoFields::Command command;
//   command.servo = 0.5;
//   Stm32ServoFields::command_value(command, "servo");   // 0.5
//   Stm32ServoFields::is_zero(command);                  // false: a servo position is no stop
class Stm32ServoFields
{
public:
  using State = rover_msgs::msg::Stm32ServoBoardState;
  using Command = rover_msgs::msg::Stm32ServoBoardCommand;
  using Time = builtin_interfaces::msg::Time;

  // The program's name in the diagnostics.
  static constexpr char kKind[] = "stm32_servo";

  // Every value blank.
  static State blank_state();

  // The state fields by name, motor1.* only, and the command fields.
  static const std::vector<std::string> & state_names();
  static const std::vector<std::string> & command_names();

  // As Stm32Fields::set_state; motor2 is no field here.
  static bool set_state(State & state, const std::string & name, double value, const Time & stamp);

  // The header and the board name.
  static void label(State & state, const std::string & board, const Time & stamp);

  // The value of a command field; empty when it is NaN, below 0 for the servo, or no field.
  static std::optional<double> command_value(const Command & command, const std::string & name);

  // True for a command that moves nothing: the duty is set and 0, and no servo position is set.
  static bool is_zero(const Command & command);

  // A board of this class has no rest of its own: its stop is the zero duty.
  static bool is_rest(const Command & /*command*/) {return false;}
};

}  // namespace rover_can_boards
