// The one table of the fields of OdriveAxisState and OdriveAxisCommand by name, such as
// axis_state or input_velocity, as boards.yaml names them.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rover_msgs/msg/odrive_axis_command.hpp"
#include "rover_msgs/msg/odrive_axis_state.hpp"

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
  using State = rover_msgs::msg::OdriveAxisState;
  using Command = rover_msgs::msg::OdriveAxisCommand;
  using Time = builtin_interfaces::msg::Time;

  // The program's name in the diagnostics.
  static constexpr char kKind[] = "odrive";

  // Every value blank.
  static State blank_state();

  static const std::vector<std::string> & state_names();
  static const std::vector<std::string> & command_names();

  // Sets the field and the stamp of its frame (status_stamp for the heartbeat's fields,
  // estimates_stamp for the estimates). False, changing nothing, for a name that is no state field.
  static bool set_state(State & state, const std::string & name, double value, const Time & stamp);

  // The header and the names of the frame that caused the state.
  static void label(
    State & state, const std::string & board, const std::string & frame, const Time & stamp);

  // The value of a command field; empty when it is NaN, -1 or false (not set), or no field.
  static std::optional<double> command_value(const Command & command, const std::string & name);

  // True for a command that gives the axis no motion: no position is given and the velocity is 0,
  // or the estop is set.
  static bool is_zero(const Command & command);
};

}  // namespace rover_can_boards
