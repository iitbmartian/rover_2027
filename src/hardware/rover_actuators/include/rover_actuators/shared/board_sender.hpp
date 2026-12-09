// The sending side of one STM32 board: its tx topic, the heartbeat numbers it
// is sent, the count of refused commands and its diagnostics entry. The replies are not read here:
// can_manager of rover_can judges them and reports the board's health.
#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_actuators/shared/frame_params.hpp"
#include "rover_actuators/shared/required_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"

namespace rover_actuators
{

// Example: the board of a node with parameter device set to wrist:
//   const RequiredParams required(*this, "wrist");
//   BoardSender link(*this, required);   // can/wrist/tx, diagnostics, heartbeat numbers
//   link.start(node_id);            // the heartbeat begins
//   link.send(*motor_pair_command(layout, 0.5, 0.0));
// The heartbeat frame (type, length, fields), its period and value_max have no default: configs/
// gives them, and a missing one stops the node with its name.
class BoardSender
{
public:
  using Status = std::function<void (diagnostic_msgs::msg::DiagnosticStatus &)>;

  // Declares device, heartbeat.*, diagnostics_topic, diagnostics_rate, tx_topic and tx_depth.
  BoardSender(rclcpp::Node & node, const RequiredParams & required)
  : node_(node), device_(device_param(node)), random_(std::random_device{}())
  {
    beat_ = required.message("heartbeat", {"first", "second"});
    period_ = required.seconds("heartbeat.period", true);
    value_max_ = static_cast<int>(required.integer("heartbeat.value_max", 0, 1 << 20));
    if (!write(beat_, {static_cast<double>(value_max_), static_cast<double>(value_max_)})) {
      throw std::invalid_argument("parameter heartbeat.value_max does not fit in the heartbeat");
    }
    diagnostics_ = std::make_unique<DecoderDiagnostics>(node, std::vector<std::string>{device_});
    diagnostics_->extra(
      [this](std::size_t, diagnostic_msgs::msg::DiagnosticStatus & status) {report(status);});
    tx_ = node.create_publisher<rover_msgs::msg::CanFrame>(
      device_topic(node.declare_parameter<std::string>("tx_topic", "can/{device}/tx"), device_),
      depth_param(node, "tx_depth", 100));
  }

  // The board's node id; starts the heartbeat.
  void start(uint8_t node_id)
  {
    node_id_ = node_id;
    if (period_ > 0.0) {
      timer_ = node_.create_wall_timer(
        std::chrono::duration<double>(period_), [this]() {beat();});
    }
  }

  void send(const OutFrame & frame) {tx_->publish(can_message(frame, node_.now()));}

  // A frame without data of its own, e.g. a start message.
  void send(uint8_t type, uint8_t length) {send(OutFrame{{node_id_, type, length}, {}});}

  // While paused no heartbeat is sent.
  void pause(bool paused) {paused_ = paused;}

  void status(Status more) {more_ = std::move(more);}
  DecodeCounts & counts() {return diagnostics_->board(0);}

private:
  void beat()
  {
    if (paused_) {
      return;
    }
    std::uniform_int_distribution<int> any(0, value_max_);
    const int a = any(random_);
    const int b = any(random_);
    const auto data = write(beat_, {static_cast<double>(a), static_cast<double>(b)});
    send(OutFrame{{node_id_, beat_.type, beat_.length}, *data});
  }

  void report(diagnostic_msgs::msg::DiagnosticStatus & status)
  {
    add_value(status, "heartbeat", period_ <= 0.0 ? "off" : paused_ ? "paused" : "sending");
    if (more_) {
      more_(status);
    }
  }

  rclcpp::Node & node_;
  std::string device_;
  uint8_t node_id_ = 0;
  Message beat_;
  double period_ = 0.0;
  int value_max_ = 0;
  bool paused_ = false;
  std::mt19937 random_;
  Status more_;
  std::unique_ptr<DecoderDiagnostics> diagnostics_;
  rclcpp::Publisher<rover_msgs::msg::CanFrame>::SharedPtr tx_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_actuators
