// A wheel board, what it says: one WheelBoardState per sensors frame and one WheelLimitEvent per
// limit frame. Every frame is published as it arrives: nothing is stored, repeated or thinned.
// Layouts, state bits and protocol version come from configs/can/boards.yaml (class wheel).
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/codec/board_params.hpp"
#include "rover_can_bus/codec/decoder_diagnostics.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/wheel_board_state.hpp"
#include "rover_msgs/msg/wheel_limit_event.hpp"
#include "rover_sensors/shared/frame_params.hpp"
#include "rover_sensors/stm32_blackpill/board_decoder.hpp"
#include "rover_sensors/stm32_blackpill/wheel/board_state.hpp"
#include "rover_sensors/stm32_blackpill/wheel/wheel_frame_codec.hpp"
#include "rover_sensors/stm32_blackpill/wheel/wheel_params.hpp"

namespace rover_sensors
{

// The wheel board of parameter device (fr, fl, br or bl), on topics of its own.
//
// Example: in BoardSensorNode, for the board class wheel with device fr:
//   WheelDecoder decoder(*this);      // publishes hw/drive/fr/wheel_state and hw/drive/fr/limit
//   decoder.boards();                 // fr
class WheelDecoder : public OneBoardDecoder
{
public:
  explicit WheelDecoder(rclcpp::Node & node)
  : OneBoardDecoder(node), node_(node), params_(WheelParams::read(node))
  {
    // the four wheels were one node with a value per wheel: now a node is one wheel
    codec::removed_param(node, "config_hash." + boards().front(), "config_hash");
    // below zero: the hash of the board's configuration is not checked
    const auto hash = codec::int_param(node, "config_hash", -1, -1, 0xFFFF);
    state_ = BoardState(params_.bits, params_.protocol_version, static_cast<int>(hash));
    const auto sensor_qos = codec::depth_param(node, "sensor_depth", 1000);
    const auto topic = [&node, this](const std::string & name, const std::string & fallback) {
        const auto pattern = node.declare_parameter<std::string>(name, fallback);
        return codec::device_topic(pattern, boards().front());
      };
    states_ = node.create_publisher<rover_msgs::msg::WheelBoardState>(
      topic("state_topic", "hw/drive/{device}/wheel_state"), sensor_qos);
    events_ = node.create_publisher<rover_msgs::msg::WheelLimitEvent>(
      topic("limit_topic", "hw/drive/{device}/limit"), sensor_qos);
  }

  std::vector<uint8_t> read_types() const override
  {
    return {params_.sensors.type(), params_.reply.type(), params_.limit.type()};
  }

  std::optional<bool> decode(std::size_t, const rover_msgs::msg::CanFrame & frame) override
  {
    const WheelFrameCodec * matched = nullptr;
    for (const WheelFrameCodec * known : {&params_.sensors, &params_.reply, &params_.limit}) {
      if (frame.type == known->type()) {
        matched = known;
      }
    }
    if (matched == nullptr) {
      return std::nullopt;  // a type we have no use for
    }
    const auto values = matched->read(frame.data, frame.length);
    if (!values) {
      return false;
    }
    heard_ = true;
    const std::vector<double> & v = *values;
    if (matched == &params_.sensors) {
      publish_state(frame, v);
    } else if (matched == &params_.reply) {
      state_.reply(static_cast<int>(v[1]), static_cast<int>(v[2]), static_cast<int>(v[3]));
    } else {
      publish_limit(frame, v[0] != 0.0, v[1] != 0.0);
    }
    return true;
  }

  // ready, and why the board is not, or a filter fault or a pressed limit switch.
  void report(std::size_t, diagnostic_msgs::msg::DiagnosticStatus & status) const override
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const auto flags = state_.flags();
    codec::add_value(status, "ready", flags & BoardState::kReady ? "true" : "false");
    if (heard_ && !state_.not_ready().empty()) {
      status.level = DiagnosticStatus::WARN;
      status.message = "not ready: " + state_.not_ready();
    } else if (flags & BoardState::kFilterFault) {
      status.level = DiagnosticStatus::WARN;
      status.message = "steering angle filter fault";
    } else if (flags & (BoardState::kLimitLeft | BoardState::kLimitRight)) {
      status.level = DiagnosticStatus::WARN;
      status.message = "steering limit switch pressed";
    }
  }

private:
  void publish_state(const rover_msgs::msg::CanFrame & frame, const std::vector<double> & v)
  {
    auto out = std::make_unique<rover_msgs::msg::WheelBoardState>();
    out->header.stamp = frame.header.stamp;
    out->wheel = boards().front();
    out->drive_current = static_cast<float>(v[0]);
    out->steer_current = static_cast<float>(v[1]);
    out->drive_velocity = v[2];
    out->steer_angle = v[3];
    out->flags = state_.flags();
    states_->publish(std::move(out));
  }

  void publish_limit(const rover_msgs::msg::CanFrame & frame, bool left, bool right)
  {
    if ((left && !state_.left()) || (right && !state_.right())) {
      RCLCPP_WARN(
        node_.get_logger(), "%s: steering limit switch %s pressed, the board blocks that direction",
        boards().front().c_str(), left && right ? "left and right" : left ? "left" : "right");
    }
    state_.limit(left, right);
    auto out = std::make_unique<rover_msgs::msg::WheelLimitEvent>();
    out->header.stamp = frame.header.stamp;
    out->wheel = boards().front();
    out->left = left;
    out->right = right;
    events_->publish(std::move(out));
  }

  rclcpp::Node & node_;
  const WheelParams params_;
  BoardState state_;
  bool heard_ = false;  // a frame of the board was read
  rclcpp::Publisher<rover_msgs::msg::WheelBoardState>::SharedPtr states_;
  rclcpp::Publisher<rover_msgs::msg::WheelLimitEvent>::SharedPtr events_;
};

}  // namespace rover_sensors
