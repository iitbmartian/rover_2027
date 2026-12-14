// A frame field read from the parameters <name>.offset, .type, .scale and .mask, and a message
// received or sent from <name>.type, .length and its fields.
#pragma once

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/codec/codec.hpp"

namespace rover_can_bus::codec
{

// Works for a node and a lifecycle node. Throws std::invalid_argument naming the parameter.
template<typename NodeT>
Field field_param(
  NodeT & node, const std::string & name, int offset, const std::string & type,
  double scale = 1.0, uint32_t default_mask = 0xFFFFFFFF)
{
  Field field;
  field.offset = static_cast<int>(node.template declare_parameter<int64_t>(name + ".offset",
      offset));
  const auto type_name = node.template declare_parameter<std::string>(name + ".type", type);
  field.scale = node.template declare_parameter<double>(name + ".scale", scale);
  const auto mask = node.template declare_parameter<int64_t>(name + ".mask", default_mask);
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
  if (mask < 1 || mask > 0xFFFFFFFF || (field.type == Type::kFloat32 && mask != 0xFFFFFFFF)) {
    throw std::invalid_argument(
            "parameter " + name + ".mask must be 1 to 0xFFFFFFFF, and unset for a float32");
  }
  field.mask = static_cast<uint32_t>(mask);
  return field;
}

template<typename NodeT>
int64_t integer_param(
  NodeT & node, const std::string & name, int64_t fallback, int64_t low, int64_t high)
{
  const int64_t value = node.template declare_parameter<int64_t>(name, fallback);
  if (value < low || value > high) {
    throw std::invalid_argument(
            "parameter " + name + " must be " + std::to_string(low) + " to " +
            std::to_string(high));
  }
  return value;
}

struct FieldDefault
{
  const char * name;
  int offset;
  const char * type;
  uint32_t mask = 0xFFFFFFFF;
};

// <name>.type, <name>.length and the fields <name>.<field>, which have to lie inside the length.
template<typename NodeT>
Message message_param(
  NodeT & node, const std::string & name, int type, int length,
  const std::vector<FieldDefault> & fields)
{
  Message message;
  message.type = static_cast<uint8_t>(integer_param(node, name + ".type", type, 0, 255));
  message.length = static_cast<uint8_t>(integer_param(node, name + ".length", length, 0, 8));
  for (const auto & spec : fields) {
    const std::string key = name + "." + spec.name;
    const Field field = field_param(node, key, spec.offset, spec.type, 1.0, spec.mask);
    if (field.offset + size_of(field.type) > message.length) {
      throw std::invalid_argument(
              "parameter " + key + ".offset puts the field outside " + name + ".length");
    }
    message.fields.push_back(field);
  }
  return message;
}

}  // namespace rover_can_bus::codec
