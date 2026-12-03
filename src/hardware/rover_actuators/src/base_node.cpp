// The link base: base_commands (-1..1, two motors) to the board, its readings on base_readings and
// its limit switches on ls_base, and a heartbeat.
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/arm_logic.hpp"
#include "rover_actuators/board_link.hpp"
#include "rover_msgs/msg/base_command.hpp"
#include "rover_msgs/msg/base_readings.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"

namespace rover_actuators
{

using rover_msgs::msg::BaseCommand;
using rover_msgs::msg::BaseReadings;
using rover_msgs::msg::CanFrame;
using std_msgs::msg::Int8MultiArray;

class BaseNode : public rclcpp::Node
{
public:
  explicit BaseNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("base", options), link_(*this, 1, "uint8")
  {
    const uint8_t node_id = node_id_param(*this, "node_id", 8);
    command_.frame = frame_param(*this, "command", node_id, 18, 4);
    command_.first = motor_param(*this, "command.velocity", command_.frame, 0, 1, 1);
    command_.second = motor_param(*this, "command.velocity_2", command_.frame, 2, 3, 1);
    command_.pwm_max = pwm_max_param(*this, "command", {command_.first, command_.second});
    feedback_ = message_param(
      *this, "feedback", 2, 6, {{"quad_1", 0, "uint16"}, {"quad_2", 2, "uint16"},
        {"current", 4, "uint16"}});
    limit_ = message_param(*this, "limit", 10, 2, {{"left", 0, "uint8"}, {"right", 1, "uint8"}});

    readings_ = create_publisher<BaseReadings>(
      declare_parameter<std::string>("readings_topic", "base_readings"),
      depth_param(*this, "state_depth", 100));
    switches_ = create_publisher<Int8MultiArray>(
      declare_parameter<std::string>("limit_switch_topic", "ls_base"),
      depth_param(*this, "limit_depth", 100));
    commands_ = create_subscription<BaseCommand>(
      declare_parameter<std::string>("command_topic", "base_commands"),
      depth_param(*this, "command_depth", 10),
      [this](BaseCommand::ConstSharedPtr msg) {on_command(*msg);});
    link_.start(
      node_id, {feedback_.type, limit_.type},
      [this](const CanFrame & msg) {return on_frame(msg);});
  }

private:
  void on_command(const BaseCommand & msg)
  {
    // the position field of the command is not part of the board's frame
    const auto frame = motor_pair_command(command_, msg.velocity, msg.velocity_2);
    if (!frame) {
      ++link_.counts().refused;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "command refused, not finite or outside -1..1: velocity %f velocity_2 %f", msg.velocity,
        msg.velocity_2);
      return;
    }
    link_.send(*frame);
  }

  std::optional<bool> on_frame(const CanFrame & msg)
  {
    if (msg.type == feedback_.type) {
      const auto values = reading(feedback_, frame_data(msg), msg.length, UINT16_MAX);
      if (!values) {
        return false;
      }
      BaseReadings out;
      out.header.stamp = msg.header.stamp;
      out.quad_1 = (*values)[0];
      out.quad_2 = (*values)[1];
      out.current = (*values)[2];
      readings_->publish(out);
      return true;
    }
    if (msg.type == limit_.type) {
      const auto values = read(limit_, frame_data(msg), msg.length);
      if (!values) {
        return false;
      }
      Int8MultiArray out;
      out.data = {
        static_cast<int8_t>((*values)[0] != 0), static_cast<int8_t>((*values)[1] != 0)};
      switches_->publish(out);
      return true;
    }
    return std::nullopt;
  }

  BoardLink link_;
  MotorPairLayout command_;
  Message feedback_, limit_;
  rclcpp::Publisher<BaseReadings>::SharedPtr readings_;
  rclcpp::Publisher<Int8MultiArray>::SharedPtr switches_;
  rclcpp::Subscription<BaseCommand>::SharedPtr commands_;
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::BaseNode)
