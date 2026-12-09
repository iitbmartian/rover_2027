// The CAN values of a board node, read from its parameters. No value is written here as a fallback:
// frame types, lengths, offsets, scales, ids and board names come from configs/can through
// rover_configs, which writes one parameter file for each node. A value that is missing stops the
// node with a message that names the parameter.
#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can/codec/codec.hpp"

namespace rover_sensors
{

namespace codec = rover_can::codec;

// Reads the parameters of one node that have no default. Every method declares what it reads, so a
// value is declared once.
//
// Example: in a node constructor, the layout of a frame from <name>.type, <name>.length and
// <name>.<field>.offset, .type and .scale:
//   RequiredParameters required(*this);
//   const codec::Message feedback = required.message("feedback", {"quad_1", "quad_2"});
class RequiredParameters
{
public:
  explicit RequiredParameters(rclcpp::Node & node)
  : node_(node) {}

  // The parameter, or std::invalid_argument naming it when no file or argument gave it.
  template<typename T>
  T read(const std::string & name) const
  {
    try {
      return node_.declare_parameter<T>(name);
    } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
      throw std::invalid_argument(
              "parameter " + name + " is unset: configs/can gives it, in the file of this node in "
              "share/rover_configs/ros");
    }
  }

  // A whole number from low to high.
  int64_t integer(const std::string & name, int64_t low, int64_t high) const
  {
    const int64_t value = read<int64_t>(name);
    if (value < low || value > high) {
      throw std::invalid_argument(
              "parameter " + name + " must be " + std::to_string(low) + " to " +
              std::to_string(high));
    }
    return value;
  }

  // A period or timeout in s, above zero.
  double seconds(const std::string & name) const
  {
    const double value = read<double>(name);
    if (!(value > 0.0 && value <= 1e6)) {
      throw std::invalid_argument("parameter " + name + " must be above zero");
    }
    return value;
  }

  // Whether a file or the command line gave the parameter: for values that may be left out.
  bool given(const std::string & name) const
  {
    return node_.get_node_parameters_interface()->get_parameter_overrides().count(name) != 0;
  }

  // The whole number, or nullopt when it was left out.
  std::optional<int64_t> optional_integer(const std::string & name) const
  {
    if (!given(name)) {
      return std::nullopt;
    }
    return read<int64_t>(name);
  }

  // A field from <name>.offset, .type and .scale, and .mask when given. It has to lie inside 8
  // bytes.
  codec::Field field(const std::string & name) const
  {
    codec::Field result;
    result.offset = static_cast<int>(read<int64_t>(name + ".offset"));
    const auto type_name = read<std::string>(name + ".type");
    result.scale = read<double>(name + ".scale");
    const auto parsed = codec::type_from_name(type_name);
    if (!parsed) {
      throw std::invalid_argument("parameter " + name + ".type is not a known type: " + type_name);
    }
    result.type = *parsed;
    if (result.offset < 0 || result.offset + codec::size_of(result.type) > 8) {
      throw std::invalid_argument("parameter " + name + ".offset puts the field outside 8 bytes");
    }
    if (!(result.scale != 0.0) || result.scale != result.scale) {
      throw std::invalid_argument("parameter " + name + ".scale must be a number other than zero");
    }
    if (const auto mask = optional_integer(name + ".mask")) {
      if (*mask < 1 || *mask > 0xFFFFFFFF || (result.type == codec::Type::kFloat32 &&
        *mask != 0xFFFFFFFF))
      {
        throw std::invalid_argument(
                "parameter " + name + ".mask must be 1 to 0xFFFFFFFF, and unset for a float32");
      }
      result.mask = static_cast<uint32_t>(*mask);
    }
    return result;
  }

  // A frame from <name>.type and <name>.length, with the fields <name>.<field> in the order given.
  // Every field has to lie inside the length.
  codec::Message message(const std::string & name, const std::vector<std::string> & fields) const
  {
    codec::Message result;
    result.type = static_cast<uint8_t>(integer(name + ".type", 0, 255));
    result.length = static_cast<uint8_t>(integer(name + ".length", 0, 8));
    for (const auto & field_name : fields) {
      const std::string key = name + "." + field_name;
      const codec::Field parsed = field(key);
      if (parsed.offset + codec::size_of(parsed.type) > result.length) {
        throw std::invalid_argument(
                "parameter " + key + ".offset puts the field outside " + name + ".length");
      }
      result.fields.push_back(parsed);
    }
    return result;
  }

private:
  rclcpp::Node & node_;
};

}  // namespace rover_sensors
