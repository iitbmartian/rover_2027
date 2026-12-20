// The one table of the fields of OdriveBoardState and OdriveBoardCommand by name, such as
// axis_state or input_velocity, as boards.yaml names them.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rover_msgs/msg/odrive_board_command.hpp"
#include "rover_msgs/msg/odrive_board_state.hpp"

namespace rover_can_boards
{

// A float the board does not send is NaN, an integer -1.
//
// Example:
//   auto state = OdriveFields::blank_state();
//   OdriveFields::set_state(state, "axis_state", 8.0, stamp);   // true
class OdriveFields
{
public:
  using State = rover_msgs::msg::OdriveBoardState;
  using Command = rover_msgs::msg::OdriveBoardCommand;
  using Time = builtin_interfaces::msg::Time;

  // The program's name in the diagnostics.
  static constexpr char kKind[] = "odrive";

  // Every value blank.
  static State blank_state();

  static const std::vector<std::string> & state_names();
  static const std::vector<std::string> & command_names();

  // The axis state without motor current, where the mechanical brake holds (AXIS_STATE_IDLE).
  static constexpr int32_t kIdleState = 1;

  // Sets the field. False, changing nothing, for a name that is no state field. An estimate also
  // sets estimate_stamp; the stamp of the newest frame is the header's, set by label().
  static bool set_state(State & state, const std::string & name, double value, const Time & stamp);

  // The header and the board name.
  static void label(State & state, const std::string & board, const Time & stamp);

  // The value of a command field; empty when it is NaN, -1 or false (not set), or no field.
  static std::optional<double> command_value(const Command & command, const std::string & name);

  // True for a command with a position to go to. A velocity goes first: a sender that leaves
  // input_position at its default 0 never sends the axis to turn 0.
  static bool has_position(const Command & command);

  // True for a command that puts the axis to rest on its mechanical brake: the idle state.
  static bool is_rest(const Command & command);

  // True for a command that gives the axis no motion: the velocity is 0, or it goes to rest.
  static bool is_zero(const Command & command);
};

}  // namespace rover_can_boards
