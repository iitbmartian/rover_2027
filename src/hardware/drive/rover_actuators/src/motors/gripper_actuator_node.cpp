// The gripper, the sending side: gripper_commands (-1..1, motor and servo) to the board, the start
// message it needs before it streams (judged from gripper_readings, which rover_sensors publishes),
// and a heartbeat. When the commands stop, the motor is stopped and the servo held where it was.
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/motors/arm_logic.hpp"
#include "rover_actuators/motors/board_sender.hpp"
#include "rover_actuators/motors/gripper_logic.hpp"
#include "rover_actuators/guard/guard_node.hpp"
#include "rover_msgs/msg/gripper_command.hpp"
#include "rover_msgs/msg/gripper_readings.hpp"

namespace rover_actuators
{

using rover_msgs::msg::GripperCommand;
using rover_msgs::msg::GripperReadings;

class GripperActuatorNode : public rclcpp::Node
{
public:
  explicit GripperActuatorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("gripper_actuator", options), link_(*this)
  {
    const uint8_t node_id = node_id_param(*this, "node_id", 10);
    declare_command(node_id);
    guard_ = std::make_unique<NodeGuard>(
      *this, [this]() {stop();}, [this]() {++link_.counts().refused;});
    commands_ = create_subscription<GripperCommand>(
      declare_parameter<std::string>("command_topic", "gripper_commands"),
      depth_param(*this, "command_depth", 10),
      [this](GripperCommand::ConstSharedPtr msg) {on_command(*msg);});
    link_.start(node_id);
    declare_start();
    declare_hold();
  }

private:
  void declare_command(uint8_t node_id)
  {
    command_.frame = frame_param(*this, "command", node_id, 18, 3);
    command_.motor = motor_param(*this, "command.motor", command_.frame, 2, 0, true);
    command_.pwm_max = pwm_max_param(*this, "command", {command_.motor});
    command_.servo = command_field(*this, "command.servo", command_.frame, 1, "uint8");
    command_.servo_min = static_cast<int>(
      int_param(*this, "command.servo.min_value", 0, -(1 << 30), 1 << 30));
    command_.servo_max = static_cast<int>(
      int_param(*this, "command.servo.max_value", 255, -(1 << 30), 1 << 30));
    if (command_.servo_min > command_.servo_max) {
      throw std::invalid_argument(
              "parameter command.servo.min_value is above max_value, "
              "reverse the servo with servo.invert in directions.yaml");
    }
    if (declare_parameter<bool>("servo.invert", false)) {
      std::swap(command_.servo_min, command_.servo_max);
    }
    if (!gripper_command(command_, 0.0, -1.0) || !gripper_command(command_, 0.0, 1.0)) {
      throw std::invalid_argument(
              "parameter command.servo.min_value or max_value does not fit the servo field");
    }
  }

  void declare_start()
  {
    const uint8_t type = type_param(*this, "start.type", 20);
    const auto length = static_cast<uint8_t>(int_param(*this, "start.length", 0, 0, 8));
    const double period = seconds_param(*this, "start.period", 0.1, true);
    const double timeout = seconds_param(*this, "start.readings_timeout", 0.5);
    pause_ = declare_parameter<bool>("start.pause_heartbeat", true) && period > 0.0;
    stream_ = Stream(timeout);
    link_.pause(pause_);
    readings_ = create_subscription<GripperReadings>(
      declare_parameter<std::string>("readings_topic", "gripper_readings"),
      depth_param(*this, "state_depth", 100),
      [this](GripperReadings::ConstSharedPtr) {stream_.reading(steady_seconds());});
    if (period > 0.0) {
      start_timer_ = create_wall_timer(
        std::chrono::duration<double>(period), [this, type, length]() {
          const bool running = stream_.running(steady_seconds());
          link_.pause(pause_ && !running);
          if (!running) {
            link_.send(type, length);
          }
        });
    }

    const uint8_t check_type = type_param(*this, "sensor_check.type", 31);
    const auto check_length =
      static_cast<uint8_t>(int_param(*this, "sensor_check.length", 0, 0, 8));
    const double check = seconds_param(*this, "sensor_check.period", 0.0, true);
    if (check > 0.0) {
      if (!(check > timeout)) {
        throw std::invalid_argument(
                "parameter sensor_check.period must be 0 or above start.readings_timeout");
      }
      check_timer_ = create_wall_timer(
        std::chrono::duration<double>(check), [this, check_type, check_length]() {
          if (!stream_.running(steady_seconds())) {
            link_.send(check_type, check_length);
          }
        });
    }
  }

  void declare_hold()
  {
    const double after = seconds_param(*this, "hold.after", 0.15);
    const double period = seconds_param(*this, "hold.period", 0.1, true);
    const double tick = seconds_param(*this, "hold.tick", 0.01);
    if (period > 0.0) {
      hold_ = ServoHold(after, period);
      hold_timer_ = create_wall_timer(
        std::chrono::duration<double>(tick), [this]() {
          if (const auto servo = hold_.due(steady_seconds())) {
            link_.send(*gripper_command(command_, 0.0, *servo));  // it was accepted before
          }
        });
    }
  }

  // Motor power zero, the servo where it was last commanded: all an e-stop does here.
  void stop()
  {
    if (servo_) {
      link_.send(*gripper_command(command_, 0.0, *servo_));  // it was accepted before
    }
  }

  void on_command(const GripperCommand & msg)
  {
    if (!guard_->pass(msg.motor == 0.0, msg.header)) {
      return;
    }
    const auto frame = gripper_command(command_, msg.motor, msg.servo);
    if (!frame) {
      ++link_.counts().refused;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "command refused, not finite or outside -1..1: motor %f servo %f", msg.motor, msg.servo);
      return;
    }
    servo_ = msg.servo;
    hold_.command(msg.servo, steady_seconds());
    link_.send(*frame);
  }

  BoardSender link_;
  std::unique_ptr<NodeGuard> guard_;
  std::optional<double> servo_;  // the last accepted servo command
  GripperLayout command_;
  Stream stream_;
  ServoHold hold_;
  bool pause_ = true;
  rclcpp::Subscription<GripperReadings>::SharedPtr readings_;
  rclcpp::Subscription<GripperCommand>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr start_timer_, check_timer_, hold_timer_;
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::GripperActuatorNode)
