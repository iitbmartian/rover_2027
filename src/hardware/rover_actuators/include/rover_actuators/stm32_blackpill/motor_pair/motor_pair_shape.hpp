// The command shape of the STM32 boards that drive two motors from direction and PWM bytes (classes
// wrist and base): which message they take, what its two numbers are called in the frame, and the
// settings only they have. A shape plugs into ShapeActuator.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/shared/frame_params.hpp"
#include "rover_actuators/stm32_blackpill/motor_pair/motor_pair.hpp"
#include "rover_msgs/msg/base_command.hpp"
#include "rover_msgs/msg/wrist_command.hpp"

namespace rover_actuators
{

// swap_motors of directions.yaml, which has to be set: true when the two motors are plugged in the
// other way round, so each command goes into the other motor's bytes. A motor's invert stays with
// its command.
inline void swap_motors_param(const RequiredParams & required, MotorPairLayout & layout)
{
  if (required.value<bool>("swap_motors")) {
    std::swap(layout.first.direction, layout.second.direction);
    std::swap(layout.first.pwm, layout.second.pwm);
  }
}

// Class wrist: configs/can/boards.yaml (class wrist) names its motors vel_l and vel_r.
struct WristMotors
{
  using Message = rover_msgs::msg::WristCommand;
  static constexpr const char * kClass = "wrist";
  static constexpr const char * kTopic = "wrist_commands";
  static constexpr const char * kFirst = "vel_l";
  static constexpr const char * kSecond = "vel_r";
  static double first(const Message & msg) {return msg.vel_l;}
  static double second(const Message & msg) {return msg.vel_r;}
};

// Class base: configs/can/boards.yaml (class base) names its motors velocity and velocity_2. The
// position field of its message is not part of the board's frame.
struct BaseMotors
{
  using Message = rover_msgs::msg::BaseCommand;
  static constexpr const char * kClass = "base";
  static constexpr const char * kTopic = "base_commands";
  static constexpr const char * kFirst = "velocity";
  static constexpr const char * kSecond = "velocity_2";
  static double first(const Message & msg) {return msg.velocity;}
  static double second(const Message & msg) {return msg.velocity_2;}
};

// Example: ShapeActuator<MotorPairShape<WristMotors>> is the wrist node. The shape reads
// command.* (frame, both motors, pwm_max), the invert of each motor and swap_motors; a command of
// -1 to 1 for each motor becomes |command| * pwm_max and a direction byte.
template<typename Motors>
class MotorPairShape
{
public:
  using Command = typename Motors::Message;
  static constexpr const char * kClass = Motors::kClass;
  static constexpr const char * kTopic = Motors::kTopic;
  static constexpr const char * kTopicParameter = "command_topic";

  // The one board of the class: parameters device and node_id.
  static std::vector<Board> boards(const RequiredParams & required) {return single_board(required);}

  MotorPairShape(const RequiredParams & required, BoardSender & link)
  {
    layout_.frame = frame_param(required, "command", link.node_id());
    layout_.first = motor_param(required, std::string("command.") + Motors::kFirst, layout_.frame);
    layout_.second = motor_param(
      required, std::string("command.") + Motors::kSecond, layout_.frame);
    layout_.pwm_max = pwm_max_param(required, "command", {layout_.first, layout_.second});
    swap_motors_param(required, layout_);
  }

  void received(const Command &) {}

  bool zero(const Command & msg) const
  {
    return Motors::first(msg) == 0.0 && Motors::second(msg) == 0.0;
  }

  // nullopt when a value is not finite or outside -1..1: nothing is sent then.
  std::optional<Frames> frames(const Command & msg)
  {
    return alone(motor_pair_command(layout_, Motors::first(msg), Motors::second(msg)));
  }

  // Motor power zero: all a brake does here.
  Frames stop() {return alone(motor_pair_command(layout_, 0.0, 0.0)).value_or(Frames{});}

  std::string describe(const Command & msg) const
  {
    return std::string("not finite or outside -1..1: ") + Motors::kFirst + " " +
           std::to_string(Motors::first(msg)) + " " + Motors::kSecond + " " +
           std::to_string(Motors::second(msg));
  }

private:
  MotorPairLayout layout_;
};

}  // namespace rover_actuators
