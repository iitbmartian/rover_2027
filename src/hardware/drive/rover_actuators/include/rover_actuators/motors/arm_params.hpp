// Parameters of the frames sent to the wrist, base, gripper and ODrive boards.
#pragma once

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/motors/arm_logic.hpp"
#include "rover_can/codec/board_params.hpp"
#include "rover_msgs/msg/can_frame.hpp"

namespace rover_actuators
{

using namespace rover_can::codec;  // NOLINT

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

// <name>.direction and <name>.pwm of one motor of a command frame, and <motor>.invert of
// directions.yaml, the last part of <name>: the direction byte of a positive command is 1, or 0 when
// inverted.
inline MotorFields motor_param(
  rclcpp::Node & node, const std::string & name, const FrameSpec & frame, int direction, int pwm,
  bool invert)
{
  const std::string motor_name = name.substr(name.rfind('.') + 1);
  removed_param(node, name + ".positive_direction", motor_name + ".invert in directions.yaml");
  MotorFields motor;
  motor.direction = command_field(node, name + ".direction", frame, direction, "uint8");
  motor.pwm = command_field(node, name + ".pwm", frame, pwm, "uint8");
  motor.positive_direction =
    node.declare_parameter<bool>(motor_name + ".invert", invert) ? 0 : 1;
  return motor;
}

// swap_motors of directions.yaml: the two motors are plugged in the other way round, so each command
// goes into the other motor's bytes. A motor's invert stays with its command.
inline void swap_motors_param(rclcpp::Node & node, MotorPairLayout & layout)
{
  if (node.declare_parameter<bool>("swap_motors", false)) {
    std::swap(layout.first.direction, layout.second.direction);
    std::swap(layout.first.pwm, layout.second.pwm);
  }
}

// <name>.pwm_max, the PWM of a command of 1: it has to fit every motor's pwm field.
inline int pwm_max_param(
  rclcpp::Node & node, const std::string & name, const std::vector<MotorFields> & motors)
{
  const auto value = static_cast<int>(int_param(node, name + ".pwm_max", 255, 1, 1 << 30));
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
