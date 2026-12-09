// The command shape of the gripper board (class gripper): one motor and one servo in one frame, the
// start message the board needs before it streams (judged from gripper_readings, which rover_sensors
// publishes), and holding the servo while the commands stop. A shape plugs into BoardActuatorNode.
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/shared/frame_params.hpp"
#include "rover_actuators/stm32_blackpill/gripper/gripper_logic.hpp"
#include "rover_msgs/msg/gripper_command.hpp"
#include "rover_msgs/msg/gripper_readings.hpp"

namespace rover_actuators
{

// Example: BoardActuatorNode<GripperShape> is the gripper node. The shape declares command.*, the
// servo bytes, start.*, sensor_check.* and hold.*; it sends the start message every start.period
// until the readings say the board streams (the heartbeat is paused meanwhile), and stops the motor
// but keeps the servo where it was last commanded once the commands stop.
class GripperShape
{
public:
  using Command = rover_msgs::msg::GripperCommand;
  static constexpr const char * kClass = "gripper";
  static constexpr const char * kTopic = "gripper_commands";

  GripperShape(const RequiredParams & required, BoardSender & link, uint8_t node_id)
  : node_(required.node()), link_(link)
  {
    declare_command(required, node_id);
    declare_start(required);
    declare_hold();
  }

  GripperShape(const GripperShape &) = delete;
  GripperShape & operator=(const GripperShape &) = delete;

  bool zero(const Command & msg) const {return msg.motor == 0.0;}

  // nullopt when a value is not finite or outside -1..1: nothing is sent then.
  std::optional<OutFrame> frame(const Command & msg)
  {
    auto out = gripper_command(layout_, msg.motor, msg.servo);
    if (out) {
      servo_ = msg.servo;
      hold_.command(msg.servo, steady_seconds());
    }
    return out;
  }

  // Motor power zero, the servo where it was last commanded: all an e-stop does here. Nothing
  // before the first command.
  std::optional<OutFrame> stop() const
  {
    if (!servo_) {
      return std::nullopt;
    }
    return gripper_command(layout_, 0.0, *servo_);  // it was accepted before
  }

  std::string describe(const Command & msg) const
  {
    return "motor " + std::to_string(msg.motor) + " servo " + std::to_string(msg.servo);
  }

private:
  using GripperReadings = rover_msgs::msg::GripperReadings;

  void declare_command(const RequiredParams & required, uint8_t node_id)
  {
    layout_.frame = frame_param(required, "command", node_id);
    layout_.motor = motor_param(required, "command.motor", layout_.frame, true);
    layout_.pwm_max = pwm_max_param(required, "command", {layout_.motor});
    layout_.servo = command_field(required, "command.servo", layout_.frame);
    layout_.servo_min =
      static_cast<int>(required.integer("command.servo.min_value", -(1 << 30), 1 << 30));
    layout_.servo_max =
      static_cast<int>(required.integer("command.servo.max_value", -(1 << 30), 1 << 30));
    if (layout_.servo_min > layout_.servo_max) {
      throw std::invalid_argument(
              "parameter command.servo.min_value is above max_value, "
              "reverse the servo with servo.invert in directions.yaml");
    }
    if (node_.declare_parameter<bool>("servo.invert", false)) {
      std::swap(layout_.servo_min, layout_.servo_max);
    }
    if (!gripper_command(layout_, 0.0, -1.0) || !gripper_command(layout_, 0.0, 1.0)) {
      throw std::invalid_argument(
              "parameter command.servo.min_value or max_value does not fit the servo field");
    }
  }

  void declare_start(const RequiredParams & required)
  {
    const auto type = static_cast<uint8_t>(required.integer("start.type", 0, 31));
    const auto length = static_cast<uint8_t>(required.integer("start.length", 0, 8));
    const double period = required.seconds("start.period", true);
    const double timeout = required.seconds("start.readings_timeout");
    pause_ = node_.declare_parameter<bool>("start.pause_heartbeat", true) && period > 0.0;
    stream_ = Stream(timeout);
    link_.pause(pause_);
    readings_ = node_.create_subscription<GripperReadings>(
      node_.declare_parameter<std::string>("readings_topic", "gripper_readings"),
      depth_param(node_, "state_depth", 100),
      [this](GripperReadings::ConstSharedPtr) {stream_.reading(steady_seconds());});
    if (period > 0.0) {
      start_timer_ = node_.create_wall_timer(
        std::chrono::duration<double>(period), [this, type, length]() {
          const bool running = stream_.running(steady_seconds());
          link_.pause(pause_ && !running);
          if (!running) {
            link_.send(type, length);
          }
        });
    }

    const auto check_type = static_cast<uint8_t>(required.integer("sensor_check.type", 0, 31));
    const auto check_length = static_cast<uint8_t>(required.integer("sensor_check.length", 0, 8));
    const double check = required.seconds("sensor_check.period", true);
    if (check > 0.0) {
      if (!(check > timeout)) {
        throw std::invalid_argument(
                "parameter sensor_check.period must be 0 or above start.readings_timeout");
      }
      check_timer_ = node_.create_wall_timer(
        std::chrono::duration<double>(check), [this, check_type, check_length]() {
          if (!stream_.running(steady_seconds())) {
            link_.send(check_type, check_length);
          }
        });
    }
  }

  void declare_hold()
  {
    const double after = seconds_param(node_, "hold.after", 0.15);
    const double period = seconds_param(node_, "hold.period", 0.1, true);
    const double tick = seconds_param(node_, "hold.tick", 0.01);
    if (period > 0.0) {
      hold_ = ServoHold(after, period);
      hold_timer_ = node_.create_wall_timer(
        std::chrono::duration<double>(tick), [this]() {
          if (const auto servo = hold_.due(steady_seconds())) {
            link_.send(*gripper_command(layout_, 0.0, *servo));  // it was accepted before
          }
        });
    }
  }

  rclcpp::Node & node_;
  BoardSender & link_;
  GripperLayout layout_;
  std::optional<double> servo_;  // the last accepted servo command
  Stream stream_;
  ServoHold hold_;
  bool pause_ = true;
  rclcpp::Subscription<GripperReadings>::SharedPtr readings_;
  rclcpp::TimerBase::SharedPtr start_timer_, check_timer_, hold_timer_;
};

}  // namespace rover_actuators
