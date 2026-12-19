// The command message of one Bench tick, from the values of a run. Each box is named by the field
// it fills and goes out as typed: no sign, scale or zero is put on. No ROS node, time passed in as
// seconds.
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

#include "rover_bench/runs/run_schedule.hpp"
#include "rover_msgs/msg/odrive_axis_command.hpp"
#include "rover_msgs/msg/stm32_board_command.hpp"

namespace rover_bench
{

// Makes the command of one board for each tick; a specialisation per command message.
template<typename Command>
class CommandMaker;

// An STM32 board: motor1 and motor2 are each a duty, -1..1, sign the direction, size the PWM.
//
//   CommandMaker<Stm32BoardCommand> maker;
//   maker.make({{"motor1", -0.3}, {"motor2", 0.0}}, now)->motor1.duty;   // -0.3
template<>
class CommandMaker<rover_msgs::msg::Stm32BoardCommand>
{
public:
  using Command = rover_msgs::msg::Stm32BoardCommand;

  // The command; a motor without a value is NaN, none. Always a command.
  std::optional<Command> make(const Values & values, double /*now*/)
  {
    Command command;
    command.motor1.duty = duty(values, "motor1");
    command.motor2.duty = duty(values, "motor2");
    return command;
  }

private:
  static double duty(const Values & values, const char * motor)
  {
    const auto found = values.find(motor);
    return found == values.end() ? std::numeric_limits<double>::quiet_NaN() : found->second;
  }
};

// The CANSimple numbers and periods of configs/arm/boards.yaml that bring an axis into closed loop.
struct AxisNumbers
{
  int32_t closed_loop_state = -1;   // Set_Axis_State value of closed loop, and the axis_state reporting it
  int32_t velocity_mode = -1;       // control mode
  int32_t passthrough_input = -1;   // input mode
  double mode_resend_period = 0.0;   // s between sending the modes again while the axis runs
  double start_retry_period = 0.0;   // s between asking for closed loop
  double status_timeout = 0.0;       // s, an older axis_state is unknown
};

// An ODrive axis: input_velocity in turn/s of the motor. While the axis is not in closed loop it is
// asked for it at zero speed, every start_retry_period; a zero speed never starts it, so a stop is
// only a stop. In closed loop the speed goes out as typed, with the modes every
// mode_resend_period. After a run the axis stays in closed loop at zero speed.
//
//   CommandMaker<OdriveAxisCommand> maker(numbers);
//   maker.heard_state(8, now);                          // from hw/<board>/state
//   maker.make({{"input_velocity", 0.2}}, now);         // input_velocity 0.2, modes
template<>
class CommandMaker<rover_msgs::msg::OdriveAxisCommand>
{
public:
  using Command = rover_msgs::msg::OdriveAxisCommand;

  explicit CommandMaker(const AxisNumbers & numbers)
  : numbers_(numbers) {}

  // Other numbers and periods; what was heard and sent stays.
  void set_numbers(const AxisNumbers & numbers) {numbers_ = numbers;}

  // The axis_state of the board's state at `now`; -1: not heard.
  void heard_state(int32_t axis_state, double now)
  {
    axis_state_ = axis_state;
    heard_at_ = now;
  }

  // The command to send now, empty for nothing.
  std::optional<Command> make(const Values & values, double now)
  {
    const auto found = values.find("input_velocity");
    const double speed = found == values.end() ? 0.0 : found->second;
    Command command = none();
    if (!closed_loop(now)) {
      mode_sent_ = kNever;  // told its mode again once it runs
      if (speed == 0.0 || now - start_sent_ < numbers_.start_retry_period) {
        return std::nullopt;
      }
      start_sent_ = now;
      command.requested_state = numbers_.closed_loop_state;
      set_modes(command);
      command.input_velocity = 0.0;
      return command;
    }
    command.input_velocity = speed;
    if (now - mode_sent_ >= numbers_.mode_resend_period) {
      mode_sent_ = now;
      set_modes(command);
    }
    return command;
  }

private:
  static constexpr double kNever = -std::numeric_limits<double>::infinity();

  bool closed_loop(double now) const
  {
    return axis_state_ == numbers_.closed_loop_state &&
           now - heard_at_ <= numbers_.status_timeout;
  }

  void set_modes(Command & command) const
  {
    command.control_mode = numbers_.velocity_mode;
    command.input_mode = numbers_.passthrough_input;
  }

  // A command that sets nothing: every integer -1, every float NaN.
  static Command none()
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Command command;
    command.estop = false;
    command.requested_state = command.control_mode = command.input_mode = -1;
    command.input_position = command.velocity_feedforward = command.input_velocity = nan;
    return command;
  }

  AxisNumbers numbers_;
  int32_t axis_state_ = -1;
  double heard_at_ = kNever;
  double mode_sent_ = kNever;
  double start_sent_ = kNever;
};

}  // namespace rover_bench
