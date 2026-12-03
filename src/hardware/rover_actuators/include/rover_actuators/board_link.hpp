// One board of the wrist, base or gripper node: its tx and rx topics, the heartbeat it is sent and
// has to answer, its frame counts and its diagnostics entry.
#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_actuators/arm_params.hpp"
#include "rover_actuators/decoder_diagnostics.hpp"
#include "rover_actuators/heartbeat_logic.hpp"

namespace rover_actuators
{

inline double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class BoardLink
{
public:
  // A frame that is not a heartbeat reply: nullopt for a type the node does not read, else whether
  // it could be used.
  using Handler = std::function<std::optional<bool>(const rover_msgs::msg::CanFrame &)>;
  using Status = std::function<void (diagnostic_msgs::msg::DiagnosticStatus &)>;

  // reply_length and reply_type: the width of the sum in the board's heartbeat reply.
  BoardLink(rclcpp::Node & node, int reply_length, const std::string & reply_type)
  : node_(node), device_(device_param(node)), random_(std::random_device{}())
  {
    beat_ = message_param(
      node, "heartbeat", 0, 2, {{"first", 0, "uint8"}, {"second", 1, "uint8"}});
    reply_ = message_param(node, "heartbeat_reply", 1, reply_length,
        {{"sum", 0, reply_type.c_str()}});
    period_ = seconds_param(node, "heartbeat.period", 0.1, true);
    timeout_ = seconds_param(node, "heartbeat.timeout", 0.5);
    value_max_ = static_cast<int>(int_param(node, "heartbeat.value_max", 255, 0, 1 << 20));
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

  // Reads the board's frames and starts the heartbeat. read_types: what the handler reads.
  void start(uint8_t node_id, const std::vector<uint8_t> & read_types, Handler handler)
  {
    std::vector<uint8_t> types{reply_.type};
    for (const uint8_t type : read_types) {
      for (const uint8_t other : types) {
        if (type == other) {
          throw std::invalid_argument("the types of the received frames must differ");
        }
      }
      types.push_back(type);
    }
    node_id_ = node_id;
    handler_ = std::move(handler);
    heartbeat_.start(steady_seconds(), timeout_);
    rx_ = node_.create_subscription<rover_msgs::msg::CanFrame>(
      device_topic(node_.declare_parameter<std::string>("rx_topic", "can/{device}/rx"), device_),
      depth_param(node_, "rx_depth", 1000),
      [this](rover_msgs::msg::CanFrame::ConstSharedPtr msg) {on_frame(*msg);});
    if (period_ > 0.0) {
      timer_ = node_.create_wall_timer(
        std::chrono::duration<double>(period_), [this]() {beat();});
    }
  }

  void send(const OutFrame & frame) {tx_->publish(can_message(frame, node_.now()));}

  // A frame without data of its own, e.g. a start message.
  void send(uint8_t type, uint8_t length) {send(OutFrame{{node_id_, type, length}, {}});}

  // While paused no heartbeat is sent and none is missed.
  void pause(bool paused)
  {
    if (paused_ && !paused) {
      heartbeat_.start(steady_seconds(), timeout_);
    }
    paused_ = paused;
  }

  void status(Status more) {more_ = std::move(more);}
  DecodeCounts & counts() {return diagnostics_->board(0);}

private:
  void on_frame(const rover_msgs::msg::CanFrame & msg)
  {
    std::optional<bool> used;
    if (msg.type == reply_.type) {
      const auto values = read(reply_, frame_data(msg), msg.length);
      used = values.has_value();
      if (values) {
        heartbeat_.reply((*values)[0], steady_seconds());
      }
    } else {
      used = handler_(msg);
    }
    if (!used) {
      return;
    }
    if (*used) {
      ++counts().decoded;
    } else {
      ++counts().ignored;
      RCLCPP_WARN_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 1000,
        "frame of type %u ignored, short or out of range", msg.type);
    }
  }

  void beat()
  {
    if (paused_) {
      return;
    }
    std::uniform_int_distribution<int> any(0, value_max_);
    const int a = any(random_);
    const int b = any(random_);
    const auto data = write(beat_, {static_cast<double>(a), static_cast<double>(b)});
    heartbeat_.sent(reply_sum(a + b, reply_.fields[0]));
    send(OutFrame{{node_id_, beat_.type, beat_.length}, *data});
  }

  void report(diagnostic_msgs::msg::DiagnosticStatus & status)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    std::string state = "off";
    if (period_ > 0.0 && paused_) {
      state = "paused";
    } else if (period_ > 0.0) {
      switch (heartbeat_.state(steady_seconds())) {
        case Heartbeat::State::kOk:
          state = "ok";
          break;
        case Heartbeat::State::kSilent:
          state = "silent";
          status.level = DiagnosticStatus::ERROR;
          status.message = "silent: no heartbeat reply";
          break;
        case Heartbeat::State::kWrong:
          state = "wrong";
          status.level = DiagnosticStatus::ERROR;
          status.message = "wrong heartbeat reply";
          break;
      }
    }
    add_value(status, "heartbeat", state);
    if (more_) {
      more_(status);
    }
  }

  rclcpp::Node & node_;
  std::string device_;
  uint8_t node_id_ = 0;
  Message beat_, reply_;
  double period_ = 0.0;
  double timeout_ = 0.0;
  int value_max_ = 0;
  bool paused_ = false;
  std::mt19937 random_;
  Heartbeat heartbeat_;
  Handler handler_;
  Status more_;
  std::unique_ptr<DecoderDiagnostics> diagnostics_;
  rclcpp::Publisher<rover_msgs::msg::CanFrame>::SharedPtr tx_;
  rclcpp::Subscription<rover_msgs::msg::CanFrame>::SharedPtr rx_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_actuators
