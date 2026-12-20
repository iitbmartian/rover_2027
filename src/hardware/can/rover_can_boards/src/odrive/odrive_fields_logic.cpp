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

// A gain or a limit: below 0 is none.
double setting(double value)
{
  return value < 0.0 ? kNan : value;
}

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
    "requested_state", "control_mode", "input_mode", "input_velocity", "input_position",
    "velocity_feedforward", "pos_gain", "vel_gain", "vel_integrator_gain", "velocity_limit",
    "current_limit", "clear_errors"};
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
    state.estimate_stamp = stamp;
  } else if (name == "velocity_estimate") {
    state.velocity_estimate = value;
    state.estimate_stamp = stamp;
  } else {
    return false;
  }
  return true;
}

void OdriveFields::label(State & state, const std::string & board, const Time & stamp)
{
  state.header.stamp = stamp;
  state.board = board;
}

std::optional<double> OdriveFields::command_value(const Command & command, const std::string & name)
{
  double value = kNan;
  if (name == "requested_state") {
    value = command.requested_state < 0 ? kNan : command.requested_state;
  } else if (name == "control_mode") {
    value = command.control_mode < 0 ? kNan : command.control_mode;
  } else if (name == "input_mode") {
    value = command.input_mode < 0 ? kNan : command.input_mode;
  } else if (name == "input_velocity") {
    value = command.input_velocity;
  } else if (name == "input_position") {
    value = has_position(command) ? command.input_position : kNan;
  } else if (name == "velocity_feedforward") {
    value = has_position(command) ? command.velocity_feedforward : kNan;
  } else if (name == "pos_gain") {
    value = setting(command.pos_gain);
  } else if (name == "vel_gain") {
    value = setting(command.vel_gain);
  } else if (name == "vel_integrator_gain") {
    value = setting(command.vel_integrator_gain);
  } else if (name == "velocity_limit") {
    value = setting(command.velocity_limit);
  } else if (name == "current_limit") {
    value = setting(command.current_limit);
  } else if (name == "clear_errors") {
    value = command.clear_errors ? 1.0 : kNan;
  }
  if (std::isnan(value)) {
    return std::nullopt;
  }
  return value;
}

bool OdriveFields::has_position(const Command & command)
{
  return std::isnan(command.input_velocity) && !std::isnan(command.input_position);
}

bool OdriveFields::is_rest(const Command & command)
{
  return command.requested_state == kIdleState;
}

bool OdriveFields::is_zero(const Command & command)
{
  return is_rest(command) || command.input_velocity == 0.0;
}

}  // namespace rover_can_boards
