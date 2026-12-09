// The two wrist motors: wrist_commands (-1..1) to the board, and its heartbeat.
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuators/arm/motor_pair_params.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/shared/node_guard.hpp"
#include "rover_msgs/msg/wrist_command.hpp"

namespace rover_actuators
{

using rover_msgs::msg::WristCommand;

class WristActuatorNode : public rclcpp::Node
{
public:
  explicit WristActuatorNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("wrist_actuator", options), link_(*this)
  {
    const uint8_t node_id = node_id_param(*this, "node_id", 9);
    command_.frame = frame_param(*this, "command", node_id, 18, 4);
    command_.first = motor_param(*this, "command.vel_l", command_.frame, 0, 1, false);
    command_.second = motor_param(*this, "command.vel_r", command_.frame, 2, 3, false);
    command_.pwm_max = pwm_max_param(*this, "command", {command_.first, command_.second});
    swap_motors_param(*this, command_);

    guard_ = std::make_unique<NodeGuard>(
      *this, [this]() {stop();}, [this]() {++link_.counts().refused;});
    commands_ = create_subscription<WristCommand>(
      declare_parameter<std::string>("command_topic", "wrist_commands"),
      depth_param(*this, "command_depth", 10),
      [this](WristCommand::ConstSharedPtr msg) {on_command(*msg);});
    link_.start(node_id);
  }

private:
  // Motor power zero: all an e-stop does here.
  void stop() {link_.send(*motor_pair_command(command_, 0.0, 0.0));}

  void on_command(const WristCommand & msg)
  {
    if (!guard_->pass(msg.vel_l == 0.0 && msg.vel_r == 0.0, msg.header)) {
      return;
    }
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

  BoardSender link_;
  std::unique_ptr<NodeGuard> guard_;
  MotorPairLayout command_;
  rclcpp::Subscription<WristCommand>::SharedPtr commands_;
};

}  // namespace rover_actuators

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuators::WristActuatorNode)
