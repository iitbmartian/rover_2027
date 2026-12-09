// The wheel boards, what they say: one WheelBoardState per sensors frame and one WheelLimitEvent
// per limit frame. Every frame is published as it arrives: nothing is stored, repeated or thinned.
// Layouts, state bits, protocol version and node ids come from configs/can/classes/wheel.yaml.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_can/codec/decoder_diagnostics.hpp"
#include "rover_can/codec/wheels.hpp"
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

// The four wheel boards fr, fl, br and bl.
//
// Example: in BoardSensorNode, for the board class wheel:
//   WheelDecoder decoder(*this);
//   decoder.boards();      // fr fl br bl
class WheelDecoder : public BoardDecoder
{
public:
  explicit WheelDecoder(rclcpp::Node & node)
  : node_(node), boards_(codec::kWheelNames.begin(), codec::kWheelNames.end()),
    params_(WheelParams::read(node))
  {
    const RequiredParams required(node, "wheel");
    for (std::size_t i = 0; i < codec::kWheels; ++i) {
      // not used to read: the driver puts a board's frames on its own topic. Declared so that the
      // file says which board it is, and a test compares it with the driver's table.
      required.integer("node_id." + boards_[i], 0, required.node_id_max());
      // below zero: the hash of the board's configuration is not checked
      const auto hash = codec::int_param(node, "config_hash." + boards_[i], -1, -1, 0xFFFF);
      states_[i] = BoardState(params_.bits, params_.protocol_version, static_cast<int>(hash));
    }
    const auto sensor_qos = codec::depth_param(node, "sensor_depth", 1000);
    state_ = node.create_publisher<rover_msgs::msg::WheelBoardState>(
      node.declare_parameter<std::string>("state_topic", "hw/drive/wheel_state"), sensor_qos);
    events_ = node.create_publisher<rover_msgs::msg::WheelLimitEvent>(
      node.declare_parameter<std::string>("limit_topic", "hw/drive/limit"), sensor_qos);
  }

  const std::vector<std::string> & boards() const override {return boards_;}

  std::vector<uint8_t> read_types() const override
  {
    return {params_.sensors.type(), params_.reply.type(), params_.limit.type()};
  }

  std::optional<bool> decode(std::size_t board, const rover_msgs::msg::CanFrame & frame) override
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
    heard_[board] = true;
    const std::vector<double> & v = *values;
    if (matched == &params_.sensors) {
      publish_state(board, frame, v);
    } else if (matched == &params_.reply) {
      states_[board].reply(static_cast<int>(v[1]), static_cast<int>(v[2]), static_cast<int>(v[3]));
    } else {
      publish_limit(board, frame, v[0] != 0.0, v[1] != 0.0);
    }
    return true;
  }

  // ready, and why the board is not, or a filter fault or a pressed limit switch.
  void report(std::size_t board, diagnostic_msgs::msg::DiagnosticStatus & status) const override
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const BoardState & state = states_[board];
    const auto flags = state.flags();
    codec::add_value(status, "ready", flags & BoardState::kReady ? "true" : "false");
    if (heard_[board] && !state.not_ready().empty()) {
      status.level = DiagnosticStatus::WARN;
      status.message = "not ready: " + state.not_ready();
    } else if (flags & BoardState::kFilterFault) {
      status.level = DiagnosticStatus::WARN;
      status.message = "steering angle filter fault";
    } else if (flags & (BoardState::kLimitLeft | BoardState::kLimitRight)) {
      status.level = DiagnosticStatus::WARN;
      status.message = "steering limit switch pressed";
    }
  }

private:
  void publish_state(
    std::size_t board, const rover_msgs::msg::CanFrame & frame, const std::vector<double> & v)
  {
    auto out = std::make_unique<rover_msgs::msg::WheelBoardState>();
    out->header.stamp = frame.header.stamp;
    out->wheel = boards_[board];
    out->drive_current = static_cast<float>(v[0]);
    out->steer_current = static_cast<float>(v[1]);
    out->drive_velocity = v[2];
    out->steer_angle = v[3];
    out->flags = states_[board].flags();
    state_->publish(std::move(out));
  }

  void publish_limit(
    std::size_t board, const rover_msgs::msg::CanFrame & frame, bool left, bool right)
  {
    BoardState & state = states_[board];
    if ((left && !state.left()) || (right && !state.right())) {
      RCLCPP_WARN(
        node_.get_logger(), "%s: steering limit switch %s pressed, the board blocks that direction",
        boards_[board].c_str(), left && right ? "left and right" : left ? "left" : "right");
    }
    state.limit(left, right);
    auto out = std::make_unique<rover_msgs::msg::WheelLimitEvent>();
    out->header.stamp = frame.header.stamp;
    out->wheel = boards_[board];
    out->left = left;
    out->right = right;
    events_->publish(std::move(out));
  }

  rclcpp::Node & node_;
  std::vector<std::string> boards_;
  const WheelParams params_;
  std::array<BoardState, codec::kWheels> states_;
  std::array<bool, codec::kWheels> heard_{};  // a frame of the board was read
  rclcpp::Publisher<rover_msgs::msg::WheelBoardState>::SharedPtr state_;
  rclcpp::Publisher<rover_msgs::msg::WheelLimitEvent>::SharedPtr events_;
};

}  // namespace rover_sensors
