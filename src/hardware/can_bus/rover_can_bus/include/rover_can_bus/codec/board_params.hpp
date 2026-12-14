// Parameters and helpers shared by the nodes that read a board's frames and the nodes that send
// them.
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/codec/codec.hpp"
#include "rover_can_bus/codec/field_param.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_can_bus::codec
{

// s of a clock that never jumps
inline double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline int64_t int_param(
  rclcpp::Node & node, const std::string & name, int64_t fallback, int64_t low, int64_t high)
{
  return integer_param(node, name, fallback, low, high);
}

// A period or timeout in s: above zero, or with off also zero.
inline double seconds_param(
  rclcpp::Node & node, const std::string & name, double fallback, bool off = false)
{
  const double value = node.declare_parameter<double>(name, fallback);
  if (!(value >= 0.0 && value <= 1e6) || (!off && value == 0.0)) {
    throw std::invalid_argument(
            "parameter " + name + (off ? " must be 0 (off) or above" : " must be above zero"));
  }
  return value;
}

// A setting that was replaced: refused, so that a file still setting it is not ignored without a
// word.
inline void removed_param(
  rclcpp::Node & node, const std::string & name,
  const std::string & instead)
{
  if (node.get_node_parameters_interface()->get_parameter_overrides().count(name) != 0) {
    throw std::invalid_argument("parameter " + name + " is gone, set " + instead);
  }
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

// Reliable, with the history length from the parameter <name>.
inline rclcpp::QoS depth_param(rclcpp::Node & node, const std::string & name, int fallback)
{
  return rclcpp::QoS(
    rclcpp::KeepLast(static_cast<size_t>(int_param(node, name, fallback, 1, 100000)))).reliable();
}

inline Data frame_data(const rover_msgs::msg::CanFrame & msg)
{
  Data data{};
  std::copy(msg.data.begin(), msg.data.end(), data.begin());
  return data;
}

}  // namespace rover_can_bus::codec
