// The linear base: base_commands (velocity) to the board, its position on base_position.
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuation/arm_logic.hpp"
#include "rover_actuation/arm_params.hpp"
#include "rover_actuation/decoder_diagnostics.hpp"
#include "rover_msgs/msg/base_command.hpp"
#include "rover_msgs/msg/base_position.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_actuation
{

using rover_msgs::msg::BaseCommand;
using rover_msgs::msg::BasePosition;
using rover_msgs::msg::CanFrame;

class BaseNode : public rclcpp::Node
{
public:
  explicit BaseNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("base", options)
  {
    const uint8_t node_id = node_id_param(*this, "node_id", 8);
    command_.frame = frame_param(*this, "command", node_id, 0, 4);
    command_.velocity = command_field(*this, "command.velocity", command_.frame, 0, "float32");
    feedback_type_ = type_param(*this, "feedback.type", 1);
    position_ = field_param(*this, "feedback.position", 0, "float32");

    const auto device = device_param(*this);
    diagnostics_ = std::make_unique<DecoderDiagnostics>(*this, std::vector<std::string>{device});
    tx_ = create_publisher<CanFrame>(
      device_topic(declare_parameter<std::string>("tx_topic", "can/{device}/tx"), device),
      depth_param(*this, "tx_depth", 100));
    position_publisher_ = create_publisher<BasePosition>(
      "base_position", depth_param(*this, "state_depth", 100));
    commands_ = create_subscription<BaseCommand>(
      "base_commands", depth_param(*this, "command_depth", 10),
      [this](BaseCommand::ConstSharedPtr msg) {on_command(*msg);});
    rx_ = create_subscription<CanFrame>(
      device_topic(declare_parameter<std::string>("rx_topic", "can/{device}/rx"), device),
      depth_param(*this, "rx_depth", 1000),
      [this](CanFrame::ConstSharedPtr msg) {on_frame(*msg);});
  }

private:
  void on_command(const BaseCommand & msg)
  {
    // the position field of the command is not part of the board's frame
    const auto frame = base_command(command_, msg.velocity);
    if (!frame) {
      ++diagnostics_->board(0).refused;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "command refused, not finite or out of range: velocity %f", msg.velocity);
      return;
    }
    tx_->publish(can_message(*frame, now()));
  }

  void on_frame(const CanFrame & msg)
  {
    if (msg.type != feedback_type_) {
      return;
    }
    const auto position = base_position(position_, frame_data(msg), msg.length);
    if (!position) {
      ++diagnostics_->board(0).ignored;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "position frame ignored, short or not finite");
      return;
    }
    ++diagnostics_->board(0).decoded;
    BasePosition out;
    out.header.stamp = msg.header.stamp;
    out.position = *position;
    position_publisher_->publish(out);
  }

  std::unique_ptr<DecoderDiagnostics> diagnostics_;
  BaseCommandLayout command_;
  Field position_;
  uint8_t feedback_type_ = 1;
  rclcpp::Publisher<CanFrame>::SharedPtr tx_;
  rclcpp::Publisher<BasePosition>::SharedPtr position_publisher_;
  rclcpp::Subscription<BaseCommand>::SharedPtr commands_;
  rclcpp::Subscription<CanFrame>::SharedPtr rx_;
};

}  // namespace rover_actuation

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuation::BaseNode)
