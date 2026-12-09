// Parameters of the frames sent to the STM32 boards and the ODrives. Types, lengths, offsets and
// PWM range have no default: they come from configs/ (see RequiredParams).
#pragma once

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/motor_command.hpp"
#include "rover_actuators/shared/required_params.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_actuators
{

using namespace rover_can::codec;  // NOLINT

// <name>.type and <name>.length of a frame we send.
inline FrameSpec frame_param(
  const RequiredParams & required, const std::string & name, uint8_t node_id)
{
  FrameSpec frame;
  frame.node_id = node_id;
  frame.type = static_cast<uint8_t>(required.integer(name + ".type", 0, 31));
  frame.length = static_cast<uint8_t>(required.integer(name + ".length", 0, 8));
  return frame;
}

// A field of a frame we send: it has to lie inside the length of that frame.
inline Field command_field(
  const RequiredParams & required, const std::string & name, const FrameSpec & frame)
{
  const Field field = required.field(name);
  if (field.offset + size_of(field.type) > frame.length) {
    throw std::invalid_argument("parameter " + name + ".offset puts the field outside the frame");
  }
  return field;
}

// <name>.direction and <name>.pwm of one motor of a command frame, and <motor>.invert of
// directions.yaml, the last part of <name>: the direction byte of a positive command is 1, or 0 when
// inverted.
inline MotorFields motor_param(
  const RequiredParams & required, const std::string & name, const FrameSpec & frame, bool invert)
{
  rclcpp::Node & node = required.node();
  const std::string motor_name = name.substr(name.rfind('.') + 1);
  removed_param(node, name + ".positive_direction", motor_name + ".invert in directions.yaml");
  MotorFields motor;
  motor.direction = command_field(required, name + ".direction", frame);
  motor.pwm = command_field(required, name + ".pwm", frame);
  motor.positive_direction =
    node.declare_parameter<bool>(motor_name + ".invert", invert) ? 0 : 1;
  return motor;
}

// <name>.pwm_max, the PWM of a command of 1: it has to fit every motor's pwm field.
inline int pwm_max_param(
  const RequiredParams & required, const std::string & name,
  const std::vector<MotorFields> & motors)
{
  const auto value = static_cast<int>(required.integer(name + ".pwm_max", 1, 1 << 30));
  for (const auto & motor : motors) {
    Data data{};
    if (!put_motor(data, motor, value, 1.0)) {
      throw std::invalid_argument("parameter " + name + ".pwm_max does not fit the pwm field");
    }
  }
  return value;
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
