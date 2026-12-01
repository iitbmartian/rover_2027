// Parameters and messages shared by the wrist, base and ODrive nodes.
#pragma once

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuation/arm_logic.hpp"
#include "rover_actuation/field_param.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_actuation
{

inline int64_t int_param(
  rclcpp::Node & node, const std::string & name, int64_t fallback, int64_t low, int64_t high)
{
  const int64_t value = node.declare_parameter<int64_t>(name, fallback);
  if (value < low || value > high) {
    throw std::invalid_argument(
            "parameter " + name + " must be " + std::to_string(low) + " to " +
        std::to_string(high));
  }
  return value;
}

// The board's name, from parameter "device", and a topic pattern with "{device}" filled in.
inline std::string device_param(rclcpp::Node & node)
{
  const auto device = node.declare_parameter<std::string>("device", "");
  if (device.empty()) {
    throw std::invalid_argument("parameter device must name the board");
  }
  return device;
}

inline std::string device_topic(std::string topic, const std::string & device)
{
  const auto at = topic.find("{device}");
  if (at != std::string::npos) {
    topic.replace(at, 8, device);
  }
  return topic;
}

inline uint8_t node_id_param(rclcpp::Node & node, const std::string & name, int fallback)
{
  return static_cast<uint8_t>(int_param(node, name, fallback, 0, 63));
}

inline uint8_t type_param(rclcpp::Node & node, const std::string & name, int fallback)
{
  return static_cast<uint8_t>(int_param(node, name, fallback, 0, 31));
}

// <name>.type and <name>.length of a frame we send.
inline FrameSpec frame_param(
  rclcpp::Node & node, const std::string & name, uint8_t node_id, int type, int length)
{
  FrameSpec frame;
  frame.node_id = node_id;
  frame.type = type_param(node, name + ".type", type);
  frame.length = static_cast<uint8_t>(int_param(node, name + ".length", length, 0, 8));
  return frame;
}

// A field of a frame we send: it has to lie inside the length of that frame.
inline Field command_field(
  rclcpp::Node & node, const std::string & name, const FrameSpec & frame, int offset,
  const std::string & type, double scale = 1.0)
{
  const Field field = field_param(node, name, offset, type, scale);
  if (field.offset + size_of(field.type) > frame.length) {
    throw std::invalid_argument("parameter " + name + ".offset puts the field outside the frame");
  }
  return field;
}

// Reliable, with the history length from the parameter <name>.
inline rclcpp::QoS depth_param(rclcpp::Node & node, const std::string & name, int fallback)
{
  return rclcpp::QoS(
    rclcpp::KeepLast(static_cast<size_t>(int_param(node, name, fallback, 1, 100000)))).reliable();
}

inline std::unique_ptr<rover_msgs::msg::CanFrame> can_message(
  const OutFrame & frame, const rclcpp::Time & stamp)
{
  auto msg = std::make_unique<rover_msgs::msg::CanFrame>();
  msg->header.stamp = stamp;
  msg->node_id = frame.spec.node_id;
  msg->type = frame.spec.type;
  msg->length = frame.spec.length;
  std::copy_n(frame.data.begin(), frame.spec.length, msg->data.begin());
  return msg;
}

inline Data frame_data(const rover_msgs::msg::CanFrame & msg)
{
  Data data{};
  std::copy(msg.data.begin(), msg.data.end(), data.begin());
  return data;
}

}  // namespace rover_actuation
