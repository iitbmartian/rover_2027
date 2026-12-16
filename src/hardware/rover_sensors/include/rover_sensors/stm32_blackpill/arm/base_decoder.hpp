// The link base board's readings: its feedback frames to base_readings and its limit frames, read
// as directions.yaml says, to ls_base. The layouts come from configs/can/boards.yaml (class base).
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/codec/board_params.hpp"
#include "rover_msgs/msg/base_readings.hpp"
#include "rover_msgs/msg/can_frame.hpp"
#include "rover_sensors/shared/frame_params.hpp"
#include "rover_sensors/stm32_blackpill/arm/limit_switches.hpp"
#include "rover_sensors/stm32_blackpill/board_decoder.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"

namespace rover_sensors
{

// The board of parameter device.
//
// Example: in BoardSensorNode, for the board class base:
//   BaseDecoder decoder(*this);
//   decoder.read_types();      // the types of the feedback and limit frames
class BaseDecoder : public OneBoardDecoder
{
public:
  explicit BaseDecoder(rclcpp::Node & node)
  : OneBoardDecoder(node)
  {
    const RequiredParams required(node, "base");
    feedback_ = required.message("feedback", {"quad_1", "quad_2", "current"});
    limit_ = required.message("limit", {"left", "right"});
    switch_wiring_ = limit_switches_param(node);
    readings_ = node.create_publisher<rover_msgs::msg::BaseReadings>(
      node.declare_parameter<std::string>("readings_topic", "base_readings"),
      codec::depth_param(node, "state_depth", 100));
    switches_ = node.create_publisher<std_msgs::msg::Int8MultiArray>(
      node.declare_parameter<std::string>("limit_switch_topic", "ls_base"),
      codec::depth_param(node, "limit_depth", 100));
  }

  std::vector<uint8_t> read_types() const override {return {feedback_.type, limit_.type};}

  std::optional<bool> decode(std::size_t, const rover_msgs::msg::CanFrame & msg) override
  {
    if (msg.type == feedback_.type) {
      const auto values = codec::reading(
        feedback_, codec::frame_data(msg), msg.length, largest_reading(feedback_));
      if (!values) {
        return false;
      }
      rover_msgs::msg::BaseReadings out;
      out.header.stamp = msg.header.stamp;
      out.quad_1 = (*values)[0];
      out.quad_2 = (*values)[1];
      out.current = (*values)[2];
      readings_->publish(out);
      return true;
    }
    if (msg.type == limit_.type) {
      const auto values = codec::read(limit_, codec::frame_data(msg), msg.length);
      if (!values) {
        return false;
      }
      switches_->publish(switch_wiring_.read((*values)[0], (*values)[1]));
      return true;
    }
    return std::nullopt;
  }

private:
  codec::Message feedback_, limit_;
  LimitSwitches switch_wiring_;
  rclcpp::Publisher<rover_msgs::msg::BaseReadings>::SharedPtr readings_;
  rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr switches_;
};

}  // namespace rover_sensors
