// The settings of a board node that configs/ or its settings file gives it: ids, frame layouts,
// heartbeat, gear ratios, directions, depths and timeouts. Each is declared with no default in the
// code, so a node started without its files stops at once, and the error names the parameter and
// where its value comes from. The one reader of every board node, in rover_actuators and
// rover_sensors alike.
#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can/codec/codec.hpp"

namespace rover_actuators
{

namespace codec = rover_can::codec;

// Example: in a node constructor, for the boards of class wrist:
//   const RequiredParams required(*this, "wrist");
//   const auto id = required.integer("node_id", 0, required.node_id_max());
//   const auto beat = required.message("heartbeat", {"first", "second"});
// With no heartbeat.type set, the constructor throws std::invalid_argument:
//   parameter heartbeat.type is unset: it comes from configs/can/classes/wrist.yaml, ...
class RequiredParams
{
public:
  // can_class: the class of the boards the node serves, a file name in configs/can/classes/.
  // Empty for a node that has not read its class yet.
  RequiredParams(rclcpp::Node & node, std::string can_class)
  : node_(node), can_class_(std::move(can_class)) {}

  rclcpp::Node & node() const {return node_;}

  // The value of parameter name. Throws std::invalid_argument naming the parameter and its files
  // when no file or command line sets it.
  template<typename T>
  T value(const std::string & name) const
  {
    try {
      return node_.declare_parameter<T>(name);
    } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
      const std::string file = can_class_.empty() ? "<class>" : can_class_;
      throw std::invalid_argument(
              "parameter " + name + " is unset: it comes from configs/can/classes/" + file +
              ".yaml, configs/can/nodes.yaml, configs/boards/ or the settings files of the "
              "package (config/), and is written to share/rover_configs/ros/" + node_.get_name() +
              ".yaml: start the node with those files");
    }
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
    return value<int64_t>(name);
  }

  // A whole number from low to high.
  int64_t integer(const std::string & name, int64_t low, int64_t high) const
  {
    const int64_t found = value<int64_t>(name);
    if (found < low || found > high) {
      throw std::invalid_argument(
              "parameter " + name + " must be " + std::to_string(low) + " to " +
              std::to_string(high));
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

  // The history of a topic from the parameter name, 1 to 100000, reliable.
  rclcpp::QoS depth(const std::string & name) const
  {
    return rclcpp::QoS(rclcpp::KeepLast(static_cast<size_t>(integer(name, 1, 100000)))).reliable();
  }

  // The largest frame type and the largest node id of the bus, from id_shift (the bits of the CAN
  // id that hold the type), which rover_configs gives every board node from configs/can/. Both
  // are bytes in a frame, so neither is above 255.
  int64_t type_max() const {return std::min<int64_t>((int64_t{1} << id_shift()) - 1, 255);}
  int64_t node_id_max() const
  {
    return std::min<int64_t>((int64_t{1} << (kIdBits - id_shift())) - 1, 255);
  }

  // The field <name>.offset, .type and .scale, and .mask when given (else all bits). It has to lie
  // inside 8 bytes.
  codec::Field field(const std::string & name) const
  {
    codec::Field found;
    found.offset = static_cast<int>(value<int64_t>(name + ".offset"));
    const auto type_name = value<std::string>(name + ".type");
    found.scale = value<double>(name + ".scale");
    const auto parsed = codec::type_from_name(type_name);
    if (!parsed) {
      throw std::invalid_argument("parameter " + name + ".type is not a known type: " + type_name);
    }
    found.type = *parsed;
    if (found.offset < 0 || found.offset + codec::size_of(found.type) > 8) {
      throw std::invalid_argument("parameter " + name + ".offset puts the field outside 8 bytes");
    }
    if (!(found.scale != 0.0) || found.scale != found.scale) {
      throw std::invalid_argument("parameter " + name + ".scale must be a number other than zero");
    }
    if (const auto mask = optional_integer(name + ".mask")) {
      if (*mask < 1 || *mask > kAllBits ||
        (found.type == codec::Type::kFloat32 && *mask != kAllBits))
      {
        throw std::invalid_argument(
                "parameter " + name + ".mask must be 1 to 0xFFFFFFFF, and unset for a float32");
      }
      found.mask = static_cast<uint32_t>(*mask);
    }
    return found;
  }

  // <name>.type (up to type_max, so id_shift is read), <name>.length and the fields
  // <name>.<field> in the order of fields, which have to lie inside the length.
  codec::Message message(const std::string & name, const std::vector<std::string> & fields) const
  {
    codec::Message found;
    found.type = static_cast<uint8_t>(integer(name + ".type", 0, type_max()));
    found.length = static_cast<uint8_t>(integer(name + ".length", 0, 8));
    for (const auto & field_name : fields) {
      const std::string key = name + "." + field_name;
      const codec::Field one = field(key);
      if (one.offset + codec::size_of(one.type) > found.length) {
        throw std::invalid_argument(
                "parameter " + key + ".offset puts the field outside " + name + ".length");
      }
      found.fields.push_back(one);
    }
    return found;
  }

private:
  static constexpr int64_t kAllBits = 0xFFFFFFFF;
  static constexpr int64_t kIdBits = 11;  // a standard CAN id: type and node id share them

  // Read once, as a parameter can be declared once: a second RequiredParams of the same node
  // (a reader and a codec each have one) reads the value the first one declared.
  int64_t id_shift() const
  {
    if (!id_shift_) {
      id_shift_ = node_.has_parameter("id_shift") ?
        node_.get_parameter("id_shift").as_int() :
        integer("id_shift", 1, kIdBits - 1);
    }
    return *id_shift_;
  }

  rclcpp::Node & node_;
  std::string can_class_;
  mutable std::optional<int64_t> id_shift_;
};

}  // namespace rover_actuators
