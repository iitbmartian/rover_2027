#include "rover_can_boards/stm32/stm32_fields.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace rover_can_boards
{

namespace
{

using Motor = rover_msgs::msg::Stm32MotorState;

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

// The integer of a value, -1 for one that is not a number.
template<typename T>
T whole(double value)
{
  return std::isfinite(value) ? static_cast<T>(std::llround(value)) : static_cast<T>(-1);
}

// 1 for a value other than 0, -1 for one that is not a number.
int8_t flag(double value)
{
  return std::isfinite(value) ? static_cast<int8_t>(value != 0.0 ? 1 : 0) : static_cast<int8_t>(-1);
}

// "motor1.angle" to the motor and "angle"; false for any other name.
bool split_motor(const std::string & name, int & motor, std::string & field)
{
  if (name.size() < 8 || name.compare(0, 5, "motor") != 0 || name[6] != '.' ||
    (name[5] != '1' && name[5] != '2'))
  {
    return false;
  }
  motor = name[5] - '0';
  field = name.substr(7);
  return true;
}

bool set_motor(Motor & motor, const std::string & field, double value, const Stm32Fields::Time & at)
{
  if (field == "angle") {
    motor.angle = value;
  } else if (field == "angle_range") {
    motor.angle_range = value;
    return true;
  } else if (field == "velocity") {
    motor.velocity = value;
  } else if (field == "current") {
    motor.current = value;
  } else if (field == "board_time") {
    motor.board_time = value;
  } else if (field == "board_time_range") {
    motor.board_time_range = value;
    return true;
  } else if (field == "encoder") {
    motor.encoder = value;
  } else if (field == "encoder_range") {
    motor.encoder_range = value;
    return true;
  } else if (field == "magnet") {
    motor.magnet = value;
  } else if (field == "magnet_range") {
    motor.magnet_range = value;
    return true;
  } else if (field == "rate") {
    motor.rate = value;
  } else if (field == "limit1") {
    motor.limit1 = flag(value);
    return true;
  } else if (field == "limit2") {
    motor.limit2 = flag(value);
    return true;
  } else {
    return false;
  }
  motor.stamp = at;
  return true;
}

bool set_sensors(
  rover_msgs::msg::Stm32BoardSensors & sensors, const std::string & field, double value,
  const Stm32Fields::Time & at)
{
  if (field == "magnetic_encoder_status") {
    sensors.magnetic_encoder_status = whole<int32_t>(value);
  } else if (field == "imu_status") {
    sensors.imu_status = whole<int32_t>(value);
  } else if (field == "imu_ok") {
    sensors.imu_ok = flag(value);
  } else if (field == "i2c_errors") {
    sensors.i2c_errors = whole<int64_t>(value);
  } else {
    return false;
  }
  sensors.stamp = at;
  return true;
}

}  // namespace

Stm32Fields::State Stm32Fields::blank_state()
{
  State state;
  for (Motor * motor : {&state.motor1, &state.motor2}) {
    motor->angle = kNan;
    motor->angle_range = kNan;
    motor->velocity = kNan;
    motor->current = kNan;
    motor->board_time = kNan;
    motor->board_time_range = kNan;
    motor->encoder = kNan;
    motor->encoder_range = kNan;
    motor->magnet = kNan;
    motor->magnet_range = kNan;
    motor->rate = kNan;
    motor->limit1 = -1;
    motor->limit2 = -1;
  }
  state.sensors.magnetic_encoder_status = -1;
  state.sensors.imu_status = -1;
  state.sensors.imu_ok = -1;
  state.sensors.i2c_errors = -1;
  return state;
}

const std::vector<std::string> & Stm32Fields::state_names()
{
  static const std::vector<std::string> names = {
    "motor1.angle", "motor1.angle_range", "motor1.velocity", "motor1.current", "motor1.limit1",
    "motor1.limit2", "motor1.board_time", "motor1.board_time_range", "motor1.encoder",
    "motor1.encoder_range", "motor1.magnet", "motor1.magnet_range", "motor1.rate",
    "motor2.angle", "motor2.angle_range", "motor2.velocity", "motor2.current", "motor2.limit1",
    "motor2.limit2", "motor2.board_time", "motor2.board_time_range", "motor2.encoder",
    "motor2.encoder_range", "motor2.magnet", "motor2.magnet_range", "motor2.rate",
    "sensors.magnetic_encoder_status", "sensors.imu_status", "sensors.imu_ok",
    "sensors.i2c_errors"};
  return names;
}

const std::vector<std::string> & Stm32Fields::command_names()
{
  static const std::vector<std::string> names = {
    "motor1.duty", "motor2.duty", "request_check", "end_zero", "end_invert", "end_limit"};
  return names;
}

bool Stm32Fields::set_state(
  State & state, const std::string & name, double value, const Time & stamp)
{
  int number = 0;
  std::string field;
  if (split_motor(name, number, field)) {
    return set_motor(number == 1 ? state.motor1 : state.motor2, field, value, stamp);
  }
  if (name.compare(0, 8, "sensors.") == 0) {
    return set_sensors(state.sensors, name.substr(8), value, stamp);
  }
  return false;
}

void Stm32Fields::label(
  State & state, const std::string & board, const std::string & frame, const Time & stamp)
{
  state.header.stamp = stamp;
  state.board = board;
  state.frame = frame;
}

std::optional<double> Stm32Fields::command_value(const Command & command, const std::string & name)
{
  double value = kNan;
  if (name == "motor1.duty") {
    value = command.motor1.duty;
  } else if (name == "motor2.duty") {
    value = command.motor2.duty;
  } else if (name == "request_check") {
    value = command.request_check ? 1.0 : kNan;
  } else if (name == "end_zero") {
    value = command.end_zero < 0 ? kNan : command.end_zero;
  } else if (name == "end_invert") {
    value = command.end_invert < 0 ? kNan : command.end_invert;
  } else if (name == "end_limit") {
    value = command.end_limit < 0 ? kNan : command.end_limit;
  }
  if (std::isnan(value)) {
    return std::nullopt;
  }
  return value;
}

bool Stm32Fields::is_zero(const Command & command)
{
  const auto first = command_value(command, "motor1.duty");
  const auto second = command_value(command, "motor2.duty");
  if (!first && !second) {
    return false;
  }
  return (!first || *first == 0.0) && (!second || *second == 0.0);
}

}  // namespace rover_can_boards
