// The two wrist motors: wrist_commands (-1..1) to the board, its readings on wrist_readings, and a
// heartbeat.
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuation/arm_logic.hpp"
#include "rover_actuation/board_link.hpp"
#include "rover_msgs/msg/wrist_command.hpp"
#include "rover_msgs/msg/wrist_readings.hpp"

namespace rover_actuation
{

using rover_msgs::msg::CanFrame;
using rover_msgs::msg::WristCommand;
using rover_msgs::msg::WristReadings;

class WristNode : public rclcpp::Node
{
public:
  explicit WristNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("wrist", options), link_(*this, 2, "uint16")
  {
    const uint8_t node_id = node_id_param(*this, "node_id", 9);
    command_.frame = frame_param(*this, "command", node_id, 18, 4);
    command_.first = motor_param(*this, "command.vel_l", command_.frame, 0, 1, 1);
    command_.second = motor_param(*this, "command.vel_r", command_.frame, 2, 3, 1);
    command_.pwm_max = pwm_max_param(*this, "command", {command_.first, command_.second});
    feedback_ = message_param(
      *this, "feedback", 2, 8, {{"quad_1", 0, "uint16"}, {"quad_2", 2, "uint16"},
        {"acs_1", 4, "uint16"}, {"acs_2", 6, "uint16"}});

    readings_ = create_publisher<WristReadings>(
      declare_parameter<std::string>("readings_topic", "wrist_readings"),
      depth_param(*this, "state_depth", 100));
    commands_ = create_subscription<WristCommand>(
      declare_parameter<std::string>("command_topic", "wrist_commands"),
      depth_param(*this, "command_depth", 10),
      [this](WristCommand::ConstSharedPtr msg) {on_command(*msg);});
    link_.start(node_id, {feedback_.type}, [this](const CanFrame & msg) {return on_frame(msg);});
  }

private:
  void on_command(const WristCommand & msg)
  {
    const auto frame = motor_pair_command(command_, msg.vel_l, msg.vel_r);
    if (!frame) {
      ++link_.counts().refused;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "command refused, not finite or outside -1..1: vel_l %f vel_r %f", msg.vel_l, msg.vel_r);
      return;
    }
    link_.send(*frame);
  }

  std::optional<bool> on_frame(const CanFrame & msg)
  {
    if (msg.type != feedback_.type) {
      return std::nullopt;
    }
    const auto values = reading(feedback_, frame_data(msg), msg.length, UINT16_MAX);
    if (!values) {
      return false;
    }
    WristReadings out;
    out.header.stamp = msg.header.stamp;
    out.quad_1 = (*values)[0];
    out.quad_2 = (*values)[1];
    out.current_1 = (*values)[2];
    out.current_2 = (*values)[3];
    readings_->publish(out);
    return true;
  }

  BoardLink link_;
  MotorPairLayout command_;
  Message feedback_;
  rclcpp::Publisher<WristReadings>::SharedPtr readings_;
  rclcpp::Subscription<WristCommand>::SharedPtr commands_;
};

}  // namespace rover_actuation

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuation::WristNode)
