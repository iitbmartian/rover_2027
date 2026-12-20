// The command message of one Bench tick, from the values of a run. Each box is named by the field
// it fills and goes out as typed: no sign, scale or zero is put on. No ROS node, time passed in as
// seconds.
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

#include "rover_bench/runs/run_schedule.hpp"
#include "rover_msgs/msg/odrive_board_command.hpp"
#include "rover_msgs/msg/stm32_board_command.hpp"
#include "rover_msgs/msg/stm32_servo_board_command.hpp"

namespace rover_bench
{

// The value of a box in a run, `otherwise` when it was not given.
inline double value_of(const Values & values, const char * name, double otherwise)
{
  const auto found = values.find(name);
  return found == values.end() ? otherwise : found->second;
}

// Makes the command of one board for each tick; a specialisation per command message.
template<typename Command>
class CommandMaker;

// An STM32 board with two motors: motor1 and motor2 are each a duty, -1..1, sign the direction,
// size the PWM.
//
//   CommandMaker<Stm32BoardCommand> maker;
//   maker.make({{"motor1", -0.3}, {"motor2", 0.0}}, now)->motor1.duty;   // -0.3
template<>
class CommandMaker<rover_msgs::msg::Stm32BoardCommand>
{
public:
  using Command = rover_msgs::msg::Stm32BoardCommand;

  // The command. A motor without a value gets duty 0 (the board has none there, or it is to stand
  // still). Always a command.
  std::optional<Command> make(const Values & values, double /*now*/)
  {
    Command command;
    command.motor1.duty = value_of(values, "motor1", 0.0);
    command.motor2.duty = value_of(values, "motor2", 0.0);
    return command;
  }
};

// An STM32 board with one motor and a servo: motor1 is a duty, servo a position, 0..1.
//
//   CommandMaker<Stm32ServoBoardCommand> maker;
//   maker.make({{"motor1", 0.3}, {"servo", 0.5}}, now)->servo;   // 0.5
template<>
class CommandMaker<rover_msgs::msg::Stm32ServoBoardCommand>
{
public:
  using Command = rover_msgs::msg::Stm32ServoBoardCommand;

  // The command. A motor without a value gets duty 0, a servo without one gets none (-1) and holds.
  // Always a command.
  std::optional<Command> make(const Values & values, double /*now*/)
  {
    Command command;
    command.motor1.duty = value_of(values, "motor1", 0.0);
    command.servo = value_of(values, Box::kServo, -1.0);
    return command;
  }
};

// The CANSimple numbers and periods of configs/joints/arm/arm.yaml that bring an axis into closed
// loop.
struct AxisNumbers
{
  int32_t closed_loop_state = -1;   // closed loop, in Set_Axis_State and in axis_state
  int32_t velocity_mode = -1;       // control mode
  int32_t passthrough_input = -1;   // input mode
  double mode_resend_period = 0.0;   // s between sending the modes again while the axis runs
  double start_retry_period = 0.0;   // s between asking for closed loop
  double status_timeout = 0.0;       // s, an older axis_state is unknown
};

// An ODrive axis: input_velocity in turn/s of the motor. While the axis is not in closed loop it is
// asked for it at zero speed, every start_retry_period; a zero speed never starts it, so a stop is
// only a stop. Between two requests a command that sets nothing goes out (it encodes to no CAN
// frame), so that the board's command mux, which holds the board for bench_hold after each command,
// is told every tick that the Bench is still there. In closed loop the speed goes out as typed,
// with the modes every mode_resend_period. After a run the axis stays in closed loop at zero speed.
//
//   CommandMaker<OdriveBoardCommand> maker(numbers);
//   maker.heard_state(8, now);                          // from hw/<board>/state
//   maker.make({{"input_velocity", 0.2}}, now);         // input_velocity 0.2, modes
template<>
class CommandMaker<rover_msgs::msg::OdriveBoardCommand>
{
public:
  using Command = rover_msgs::msg::OdriveBoardCommand;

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

  // The command to send now. Always one: when it asks for nothing it sets nothing.
  std::optional<Command> make(const Values & values, double now)
  {
    const double speed = value_of(values, Box::kVelocity, 0.0);
    Command command = none();
    if (!closed_loop(now)) {
      mode_sent_ = kNever;  // told its mode again once it runs
      if (speed == 0.0 || now - start_sent_ < numbers_.start_retry_period) {
        return command;  // sets nothing, only keeps the hold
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

  // A command that sets nothing: every integer -1, the velocity and the position NaN. The gains and
  // the limits are none by default.
  static Command none()
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Command command;
    command.requested_state = command.control_mode = command.input_mode = -1;
    command.input_velocity = command.input_position = nan;
    return command;
  }

  AxisNumbers numbers_;
  int32_t axis_state_ = -1;
  double heard_at_ = kNever;
  double mode_sent_ = kNever;
  double start_sent_ = kNever;
};

}  // namespace rover_bench
