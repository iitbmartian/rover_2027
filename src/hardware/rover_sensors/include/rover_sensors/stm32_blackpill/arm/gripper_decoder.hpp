// The gripper's readings: its feedback frames to gripper_readings, and in diagnostics whether it is
// streaming. The layout and the streaming timeout come from configs/can/classes/gripper.yaml.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/codec/board_params.hpp"
#include "rover_can_bus/codec/decoder_diagnostics.hpp"
#include "rover_can_bus/codec/stream.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/gripper_readings.hpp"
#include "rover_sensors/shared/frame_params.hpp"
#include "rover_sensors/stm32_blackpill/board_decoder.hpp"

namespace rover_sensors
{

// The board of parameter device. The board streams only after it was sent a start message.
//
// Example: in BoardSensorNode, for the board class gripper:
//   GripperDecoder decoder(*this);
//   decoder.read_types();      // the type of the feedback frame
class GripperDecoder : public OneBoardDecoder
{
public:
  explicit GripperDecoder(rclcpp::Node & node)
  : OneBoardDecoder(node)
  {
    const RequiredParams required(node, "gripper");
    feedback_ = required.message("feedback", {"quad_1", "quad_2", "acs_1", "acs_2", "status"});
    stream_ = codec::Stream(required.seconds("start.readings_timeout"));
    readings_ = node.create_publisher<rover_msgs::msg::GripperReadings>(
      node.declare_parameter<std::string>("readings_topic", "gripper_readings"),
      codec::depth_param(node, "state_depth", 100));
  }

  std::vector<uint8_t> read_types() const override {return {feedback_.type};}

  std::optional<bool> decode(std::size_t, const rover_msgs::msg::CanFrame & msg) override
  {
    if (msg.type != feedback_.type) {
      return std::nullopt;
    }
    const auto values = codec::reading(
      feedback_, codec::frame_data(msg), msg.length, largest_reading(feedback_));
    if (!values) {
      return false;
    }
    stream_.reading(codec::steady_seconds());
    rover_msgs::msg::GripperReadings out;
    out.header.stamp = msg.header.stamp;
    out.quad_1 = (*values)[0];
    out.quad_2 = (*values)[1];
    out.current_1 = (*values)[2];
    out.current_2 = (*values)[3];
    out.status = (*values)[4];
    readings_->publish(out);
    return true;
  }

  // streaming, and ERROR while the board does not stream.
  void report(std::size_t, diagnostic_msgs::msg::DiagnosticStatus & status) const override
  {
    const bool running = stream_.running(codec::steady_seconds());
    codec::add_value(status, "streaming", running ? "true" : "false");
    if (!running) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "not streaming: no readings";
    }
  }

private:
  codec::Message feedback_;
  codec::Stream stream_;
  rclcpp::Publisher<rover_msgs::msg::GripperReadings>::SharedPtr readings_;
};

}  // namespace rover_sensors
