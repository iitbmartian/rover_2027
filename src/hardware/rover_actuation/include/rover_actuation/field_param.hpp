// A frame field read from the parameters <name>.offset, .type and .scale.
#pragma once

#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuation/codec.hpp"

namespace rover_actuation
{

// Works for a node and a lifecycle node. Throws std::invalid_argument naming the parameter.
template<typename NodeT>
Field field_param(NodeT & node, const std::string & name, int offset, const std::string & type,
  double scale = 1.0)
{
  Field field;
  field.offset = static_cast<int>(node.template declare_parameter<int64_t>(name + ".offset", offset));
  const auto type_name = node.template declare_parameter<std::string>(name + ".type", type);
  field.scale = node.template declare_parameter<double>(name + ".scale", scale);
  const auto parsed = type_from_name(type_name);
  if (!parsed) {
    throw std::invalid_argument("parameter " + name + ".type is not a known type: " + type_name);
  }
  field.type = *parsed;
  if (field.offset < 0 || field.offset + size_of(field.type) > 8) {
    throw std::invalid_argument("parameter " + name + ".offset puts the field outside 8 bytes");
  }
  if (!(field.scale != 0.0) || field.scale != field.scale) {
    throw std::invalid_argument("parameter " + name + ".scale must be a number other than zero");
  }
  return field;
}

}  // namespace rover_actuation
