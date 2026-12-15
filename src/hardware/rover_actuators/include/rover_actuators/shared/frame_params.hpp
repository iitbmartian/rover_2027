// Parameters of the frames sent to the ODrives. Types, lengths and offsets have no default: they
// come from configs/ and the settings files (see RequiredParams).
#pragma once

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/frame_spec.hpp"
#include "rover_actuators/shared/required_params.hpp"
#include "rover_can_bus/codec/board_params.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_actuators
{

// <name>.type, 0 to the largest type of the bus, and <name>.length of a frame we send.
inline FrameSpec frame_param(
  const RequiredParams & required, const std::string & name, uint8_t node_id)
{
  FrameSpec frame;
  frame.node_id = node_id;
  frame.type = static_cast<uint8_t>(required.integer(name + ".type", 0, required.type_max()));
  frame.length = static_cast<uint8_t>(required.integer(name + ".length", 0, 8));
  return frame;
}

// A field of a frame we send: it has to lie inside the length of that frame.
inline codec::Field command_field(
  const RequiredParams & required, const std::string & name, const FrameSpec & frame)
{
  const codec::Field field = required.field(name);
  if (field.offset + codec::size_of(field.type) > frame.length) {
    throw std::invalid_argument("parameter " + name + ".offset puts the field outside the frame");
  }
  return field;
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

}  // namespace rover_actuators
