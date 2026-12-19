// The one table of the fields of Stm32BoardState and Stm32BoardCommand by name, such as
// motor1.angle or motor2.duty, as boards.yaml names them.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rover_msgs/msg/stm32_board_command.hpp"
#include "rover_msgs/msg/stm32_board_state.hpp"

namespace rover_can_boards
{

// A float the board does not send is NaN, an integer -1; a limit is 1 pressed, 0 released.
//
// Example:
//   auto state = Stm32Fields::blank_state();
//   Stm32Fields::set_state(state, "motor1.angle", 0.5, stamp);   // true
//   Stm32Fields::set_state(state, "motor3.angle", 0.5, stamp);   // false: no such field
class Stm32Fields
{
public:
  using State = rover_msgs::msg::Stm32BoardState;
  using Command = rover_msgs::msg::Stm32BoardCommand;
  using Time = builtin_interfaces::msg::Time;

  // The program's name in the diagnostics.
  static constexpr char kKind[] = "stm32";

  // Every value blank.
  static State blank_state();

  // The state fields by name, including motor1.angle_range, and the command fields.
  static const std::vector<std::string> & state_names();
  static const std::vector<std::string> & command_names();

  // Sets the field and, for a value of a motor or of the sensors, the stamp that holds when it was
  // set. False, changing nothing, for a name that is no state field.
  static bool set_state(State & state, const std::string & name, double value, const Time & stamp);

  // The header and the names of the frame that caused the state.
  static void label(
    State & state, const std::string & board, const std::string & frame, const Time & stamp);

  // The value of a command field; empty when it is NaN, -1 or false (not set), or no field.
  static std::optional<double> command_value(const Command & command, const std::string & name);

  // True for a command that gives the motors no motion: at least one duty is set, and every duty
  // that is set is 0.
  static bool is_zero(const Command & command);
};

}  // namespace rover_can_boards
