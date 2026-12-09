// The settings of a board node that configs/ gives it: ids, frame layouts, heartbeat, gear ratios.
// Each is declared with no default in the code, so a node started without its generated file stops
// at once, and the error names the parameter and the file that holds the value.
#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can/codec/codec.hpp"

namespace rover_actuators
{

// Example: in a node constructor, for the boards of class wrist:
//   const RequiredParams required(*this, "wrist");
//   const auto node_id = static_cast<uint8_t>(required.integer("node_id", 0, 63));
//   const auto beat = required.message("heartbeat", {"first", "second"});
// With no heartbeat.type set, the constructor throws std::invalid_argument:
//   parameter heartbeat.type is unset: it comes from configs/can/classes/wrist.yaml, ...
class RequiredParams
{
public:
  // can_class: the class of the boards the node serves, a file name in configs/can/classes/.
  RequiredParams(rclcpp::Node & node, std::string can_class)
  : node_(node), can_class_(std::move(can_class)) {}

  rclcpp::Node & node() const {return node_;}

  // The value of parameter name. Throws std::invalid_argument naming the parameter and its file
  // when no file or command line sets it.
  template<typename T>
  T value(const std::string & name) const
  {
    try {
      return node_.declare_parameter<T>(name);
    } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
      throw std::invalid_argument(
              "parameter " + name + " is unset: it comes from configs/can/classes/" + can_class_ +
              ".yaml, configs/can/nodes.yaml or configs/boards/ and is written to "
              "share/rover_configs/ros/" + node_.get_name() + ".yaml: start the node with that file");
    }
  }

  int64_t integer(const std::string & name, int64_t low, int64_t high) const
  {
    const int64_t found = value<int64_t>(name);
    if (found < low || found > high) {
      throw std::invalid_argument(
              "parameter " + name + " must be " + std::to_string(low) + " to " + std::to_string(high));
    }
    return found;
  }

  // A period or timeout in s: above zero, or with off also zero.
  double seconds(const std::string & name, bool off = false) const
  {
    const double found = value<double>(name);
    if (!(found >= 0.0 && found <= 1e6) || (!off && found == 0.0)) {
      throw std::invalid_argument(
              "parameter " + name + (off ? " must be 0 (off) or above" : " must be above zero"));
    }
    return found;
  }

  // The field <name>.offset, .type and .scale. Only .mask has a default: all bits.
  rover_can::codec::Field field(const std::string & name) const
  {
    using rover_can::codec::Type;
    rover_can::codec::Field found;
    found.offset = static_cast<int>(value<int64_t>(name + ".offset"));
    const auto type_name = value<std::string>(name + ".type");
    found.scale = value<double>(name + ".scale");
    const int64_t mask = node_.declare_parameter<int64_t>(name + ".mask", kAllBits);
    const auto parsed = rover_can::codec::type_from_name(type_name);
    if (!parsed) {
      throw std::invalid_argument("parameter " + name + ".type is not a known type: " + type_name);
    }
    found.type = *parsed;
    if (found.offset < 0 || found.offset + rover_can::codec::size_of(found.type) > 8) {
      throw std::invalid_argument("parameter " + name + ".offset puts the field outside 8 bytes");
    }
    if (!(found.scale != 0.0) || found.scale != found.scale) {
      throw std::invalid_argument("parameter " + name + ".scale must be a number other than zero");
    }
    if (mask < 1 || mask > kAllBits || (found.type == Type::kFloat32 && mask != kAllBits)) {
      throw std::invalid_argument(
              "parameter " + name + ".mask must be 1 to 0xFFFFFFFF, and unset for a float32");
    }
    found.mask = static_cast<uint32_t>(mask);
    return found;
  }

  // <name>.type, <name>.length and the fields <name>.<field> in the order of fields, which have to
  // lie inside the length.
  rover_can::codec::Message message(
    const std::string & name, const std::vector<std::string> & fields) const
  {
    rover_can::codec::Message found;
    found.type = static_cast<uint8_t>(integer(name + ".type", 0, 255));
    found.length = static_cast<uint8_t>(integer(name + ".length", 0, 8));
    for (const auto & field_name : fields) {
      const std::string key = name + "." + field_name;
      const rover_can::codec::Field one = field(key);
      if (one.offset + rover_can::codec::size_of(one.type) > found.length) {
        throw std::invalid_argument(
                "parameter " + key + ".offset puts the field outside " + name + ".length");
      }
      found.fields.push_back(one);
    }
    return found;
  }

private:
  static constexpr int64_t kAllBits = 0xFFFFFFFF;

  rclcpp::Node & node_;
  std::string can_class_;
};

}  // namespace rover_actuators
