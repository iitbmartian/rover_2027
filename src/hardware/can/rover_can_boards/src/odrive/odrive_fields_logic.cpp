#include "rover_can_boards/odrive/odrive_fields.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace rover_can_boards
{

namespace
{

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

template<typename T>
T whole(double value)
{
  return std::isfinite(value) ? static_cast<T>(std::llround(value)) : static_cast<T>(-1);
}

}  // namespace

OdriveFields::State OdriveFields::blank_state()
{
  State state;
  state.axis_error = -1;
  state.axis_state = -1;
  state.procedure_result = -1;
  state.position_estimate = kNan;
  state.velocity_estimate = kNan;
  return state;
}

const std::vector<std::string> & OdriveFields::state_names()
{
  static const std::vector<std::string> names = {
    "axis_error", "axis_state", "procedure_result", "position_estimate", "velocity_estimate"};
  return names;
}

const std::vector<std::string> & OdriveFields::command_names()
{
  static const std::vector<std::string> names = {
    "estop", "requested_state", "control_mode", "input_mode", "input_position",
    "velocity_feedforward", "input_velocity"};
  return names;
}

bool OdriveFields::set_state(
  State & state, const std::string & name, double value, const Time & stamp)
{
  if (name == "axis_error") {
    state.axis_error = whole<int64_t>(value);
  } else if (name == "axis_state") {
    state.axis_state = whole<int32_t>(value);
  } else if (name == "procedure_result") {
    state.procedure_result = whole<int32_t>(value);
  } else if (name == "position_estimate") {
    state.position_estimate = value;
    state.estimates_stamp = stamp;
    return true;
  } else if (name == "velocity_estimate") {
    state.velocity_estimate = value;
    state.estimates_stamp = stamp;
    return true;
  } else {
    return false;
  }
  state.status_stamp = stamp;
  return true;
}

void OdriveFields::label(
  State & state, const std::string & board, const std::string & frame, const Time & stamp)
{
  state.header.stamp = stamp;
  state.board = board;
  state.frame = frame;
}

std::optional<double> OdriveFields::command_value(const Command & command, const std::string & name)
{
  double value = kNan;
  if (name == "estop") {
    value = command.estop ? 1.0 : kNan;
  } else if (name == "requested_state") {
    value = command.requested_state < 0 ? kNan : command.requested_state;
  } else if (name == "control_mode") {
    value = command.control_mode < 0 ? kNan : command.control_mode;
  } else if (name == "input_mode") {
    value = command.input_mode < 0 ? kNan : command.input_mode;
  } else if (name == "input_position") {
    value = command.input_position;
  } else if (name == "velocity_feedforward") {
    value = command.velocity_feedforward;
  } else if (name == "input_velocity") {
    value = command.input_velocity;
  }
  if (std::isnan(value)) {
    return std::nullopt;
  }
  return value;
}

bool OdriveFields::is_zero(const Command & command)
{
  if (command.estop) {
    return true;
  }
  const auto velocity = command_value(command, "input_velocity");
  return !command_value(command, "input_position") && velocity && *velocity == 0.0;
}

}  // namespace rover_can_boards
