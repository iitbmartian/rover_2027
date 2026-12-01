// The two wrist motors: wrist_commands to the board, its readings on wrist_encoders.
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_actuation/arm_logic.hpp"
#include "rover_actuation/arm_params.hpp"
#include "rover_actuation/decoder_diagnostics.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/wrist_command.hpp"
#include "rover_msgs/msg/wrist_encoders.hpp"

namespace rover_actuation
{

using rover_msgs::msg::CanFrame;
using rover_msgs::msg::WristCommand;
using rover_msgs::msg::WristEncoders;

class WristNode : public rclcpp::Node
{
public:
  explicit WristNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("wrist", options)
  {
    const uint8_t node_id = node_id_param(*this, "node_id", 5);
    command_.frame = frame_param(*this, "command", node_id, 0, 8);
    command_.vel_l = command_field(*this, "command.vel_l", command_.frame, 0, "float32");
    command_.vel_r = command_field(*this, "command.vel_r", command_.frame, 4, "float32");

    feedback_type_ = type_param(*this, "feedback.type", 1);
    feedback_.quad_1 = field_param(*this, "feedback.quad_1", 0, "uint8");
    feedback_.quad_2 = field_param(*this, "feedback.quad_2", 1, "uint8");
    feedback_.acs_1 = field_param(*this, "feedback.acs_1", 2, "uint8");
    feedback_.acs_2 = field_param(*this, "feedback.acs_2", 3, "uint8");
    feedback_.up = field_param(*this, "feedback.up", 4, "uint8");
    const auto bits =
      declare_parameter<std::vector<int64_t>>("feedback.up_bits", {3, 2, 1, 0});
    if (bits.size() != feedback_.up_bits.size() ||
      std::any_of(bits.begin(), bits.end(), [](int64_t b) {return b < 0 || b > 31;}))
    {
      throw std::invalid_argument("parameter feedback.up_bits must be four bit numbers");
    }
    std::copy(bits.begin(), bits.end(), feedback_.up_bits.begin());

    const auto device = device_param(*this);
    diagnostics_ = std::make_unique<DecoderDiagnostics>(*this, std::vector<std::string>{device});
    tx_ = create_publisher<CanFrame>(
      device_topic(declare_parameter<std::string>("tx_topic", "can/{device}/tx"), device),
      depth_param(*this, "tx_depth", 100));
    encoders_ = create_publisher<WristEncoders>(
      "wrist_encoders", depth_param(*this, "state_depth", 100));
    commands_ = create_subscription<WristCommand>(
      "wrist_commands", depth_param(*this, "command_depth", 10),
      [this](WristCommand::ConstSharedPtr msg) {on_command(*msg);});
    rx_ = create_subscription<CanFrame>(
      device_topic(declare_parameter<std::string>("rx_topic", "can/{device}/rx"), device),
      depth_param(*this, "rx_depth", 1000),
      [this](CanFrame::ConstSharedPtr msg) {on_frame(*msg);});
  }

private:
  void on_command(const WristCommand & msg)
  {
    const auto frame = wrist_command(command_, msg.vel_l, msg.vel_r);
    if (!frame) {
      ++diagnostics_->board(0).refused;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "command refused, not finite or out of range: vel_l %f vel_r %f", msg.vel_l, msg.vel_r);
      return;
    }
    tx_->publish(can_message(*frame, now()));
  }

  void on_frame(const CanFrame & msg)
  {
    if (msg.type != feedback_type_) {
      return;
    }
    const auto reading = wrist_reading(feedback_, frame_data(msg), msg.length);
    if (!reading) {
      ++diagnostics_->board(0).ignored;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "sensor frame ignored, short or out of range");
      return;
    }
    ++diagnostics_->board(0).decoded;
    WristEncoders out;
    out.header.stamp = msg.header.stamp;
    out.quad_1 = reading->quad_1;
    out.quad_2 = reading->quad_2;
    out.acs_1 = reading->acs_1;
    out.acs_2 = reading->acs_2;
    out.up_check.assign(reading->up_check.begin(), reading->up_check.end());
    encoders_->publish(out);
  }

  std::unique_ptr<DecoderDiagnostics> diagnostics_;
  WristCommandLayout command_;
  WristFeedbackLayout feedback_;
  uint8_t feedback_type_ = 1;
  rclcpp::Publisher<CanFrame>::SharedPtr tx_;
  rclcpp::Publisher<WristEncoders>::SharedPtr encoders_;
  rclcpp::Subscription<WristCommand>::SharedPtr commands_;
  rclcpp::Subscription<CanFrame>::SharedPtr rx_;
};

}  // namespace rover_actuation

RCLCPP_COMPONENTS_REGISTER_NODE(rover_actuation::WristNode)
