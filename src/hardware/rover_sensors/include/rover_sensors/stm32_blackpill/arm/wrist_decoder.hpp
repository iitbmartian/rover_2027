// The wrist board's readings: its feedback frames to wrist_readings. The layout comes from
// configs/can/boards.yaml (class wrist).
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/codec/board_params.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_msgs/msg/wrist_readings.hpp"
#include "rover_sensors/shared/frame_params.hpp"
#include "rover_sensors/stm32_blackpill/board_decoder.hpp"

namespace rover_sensors
{

// The board of parameter device.
//
// Example: in BoardSensorNode, for the board class wrist:
//   WristDecoder decoder(*this);
//   decoder.read_types();      // the type of the feedback frame
class WristDecoder : public OneBoardDecoder
{
public:
  explicit WristDecoder(rclcpp::Node & node)
  : OneBoardDecoder(node)
  {
    const RequiredParams required(node, "wrist");
    feedback_ = required.message("feedback", {"quad_1", "quad_2", "acs_1", "acs_2"});
    readings_ = node.create_publisher<rover_msgs::msg::WristReadings>(
      node.declare_parameter<std::string>("readings_topic", "wrist_readings"),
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
    rover_msgs::msg::WristReadings out;
    out.header.stamp = msg.header.stamp;
    out.quad_1 = (*values)[0];
    out.quad_2 = (*values)[1];
    out.current_1 = (*values)[2];
    out.current_2 = (*values)[3];
    readings_->publish(out);
    return true;
  }

private:
  codec::Message feedback_;
  rclcpp::Publisher<rover_msgs::msg::WristReadings>::SharedPtr readings_;
};

}  // namespace rover_sensors
