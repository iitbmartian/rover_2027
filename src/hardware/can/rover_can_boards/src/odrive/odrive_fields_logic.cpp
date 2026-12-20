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
  return state;
}

const std::vector<std::string> & OdriveFields::state_names()
{
  static const std::vector<std::string> names = {
    "axis_error", "axis_state", "procedure_result"};
  return names;
}

const std::vector<std::string> & OdriveFields::command_names()
{
  static const std::vector<std::string> names = {
    "requested_state", "control_mode", "input_mode", "input_velocity"};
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
  } else {
    return false;
  }
  (void)stamp;  // the header carries it: label() sets it from the newest frame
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
  }
  if (std::isnan(value)) {
    return std::nullopt;
  }
  return value;
}

bool OdriveFields::is_zero(const Command & command)
{
  const auto velocity = command_value(command, "input_velocity");
  return velocity && *velocity == 0.0;
}

}  // namespace rover_can_boards
