// Declares the parameters of the driver node and reads them into DriverSettings, the class and
// device specs and the heartbeat blocks. Needs rclcpp. A value that cannot be read does not stop
// the node from loading: it is kept in error() for configure to refuse, so the node can say why.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_can/board_rules/board_specs.hpp"
#include "rover_can/board_rules/bus_map.hpp"
#include "rover_can/can_bus/bus_settings.hpp"
#include "rover_can/can_bus/heartbeat/heartbeats.hpp"

namespace rover_can
{

// class.<class>.heartbeat.*: how the heartbeat of the boards of a class is built. An empty message
// means the class has none.
struct HeartbeatClass
{
  std::string message;
  double period{};
  int64_t value_max{};
  int64_t first_offset{};
  std::string first_type;
  int64_t second_offset{};
  std::string second_type;
  int64_t while_type{};  // -1: always
  double while_timeout{};
};

// All parameters of one driver node. A parameter that is not set stops the node
// with std::invalid_argument naming it and the file of configs/can that holds it. An unset optional
// one is empty: rx_cpus, tx_cpus, start_boards, a board's tx_depth (the tx_depth of the driver then
// holds), a message's safe, at_start and cancels, and the tx messages and heartbeat of a class.
//
// Example (inside the node's constructor):
//   BusParameters parameters(*this);  // declares everything
//   check_settings(parameters.settings());
//   const BusMap map(parameters.settings().id_shift, parameters.classes(), parameters.devices());
//   Heartbeats heartbeats = parameters.build_heartbeats(map);
//   // after a change of a restart value, with the node unconfigured:
//   parameters.reload();
class BusParameters
{
public:
  explicit BusParameters(rclcpp_lifecycle::LifecycleNode & node);

  const DriverSettings & settings() const {return settings_;}
  bool autostart() const {return autostart_;}
  const std::string & set_boards_service() const {return set_boards_service_;}
  const std::string & diagnostics_topic() const {return diagnostics_topic_;}
  const std::vector<DeviceSpec> & devices() const {return devices_;}
  const std::vector<ClassSpec> & classes() const {return classes_;}

  // The first parameter that could not be read, empty: all were.
  const std::string & error() const {return parameter_error_;}
  // Names of start_boards that are no board, comma separated.
  const std::string & unknown_at_start() const {return unknown_at_start_;}
  // The boards that start_boards leaves stopped.
  const std::set<std::string> & stopped_at_start() const {return stopped_at_start_;}

  // The heartbeats of the boards whose class has one. Throws std::invalid_argument whose message
  // starts with the parameter name.
  Heartbeats build_heartbeats(const BusMap & map) const;

  // Every name declared so far, for the table of LiveParameters.
  const std::vector<std::string> & names() const {return names_;}
  const std::map<std::string, HeartbeatClass> & heartbeat_classes() const
  {
    return heartbeat_classes_;
  }

  // Takes a live value into the settings and the heartbeat blocks. False when the name is not a
  // live one. The caller guards against the threads that read the settings.
  bool update(const std::string & name, const rclcpp::ParameterValue & value);

  // Gives the heartbeats of a running node the periods and largest numbers held here. Throws
  // std::invalid_argument as Heartbeats does.
  void apply_heartbeats(Heartbeats & heartbeats, const BusMap & map) const;

  // Why this largest number does not fit the fields of the heartbeat of the class, empty when it
  // does.
  std::string heartbeat_fit(const std::string & class_name, int64_t value_max) const;

  // Reads every value again, after a change. Whatever cannot be read is kept in error().
  void reload();

private:
  // `file` is the file of configs/can that holds the parameter, named when it is not set.
  template<typename T>
  T declare(const std::string & name, const std::string & description, const std::string & file)
  {
    // a missing value or a wrong type is kept for configure, so that the node still loads and
    // can say why
    names_.push_back(name);
    try {
      if (node_.has_parameter(name)) {  // a name listed twice, reported by configure
        return node_.get_parameter(name).get_value<T>();
      }
      return node_.declare_parameter<T>(name, describe(description));
    } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
      keep_error(name, not_set(name, file));
      return T{};
    } catch (const rclcpp::exceptions::ParameterUninitializedException &) {
      keep_error(name, not_set(name, file));
      return T{};
    } catch (const std::exception & error) {
      if (unset(name)) {
        keep_error(name, not_set(name, file));
      } else {
        keep_error(name, error);
      }
      return T{};
    }
  }

  // A lifecycle node reports a value that is not set as a type error, and reading such a value
  // throws: either way the parameter is declared and holds no value.
  bool unset(const std::string & name) const
  {
    if (!node_.has_parameter(name)) {
      return false;
    }
    try {
      return node_.get_parameter(name).get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET;
    } catch (const rclcpp::exceptions::ParameterUninitializedException &) {
      return true;
    }
  }

  // A parameter that may stay unset: the result is then empty.
  template<typename T>
  std::optional<T> declare_optional(const std::string & name, const std::string & description)
  {
    names_.push_back(name);
    try {
      if (!node_.has_parameter(name)) {
        node_.declare_parameter(
          name, rclcpp::ParameterValue(T{}).get_type(), describe(description));
      }
      T value{};
      if (node_.get_parameter(name, value)) {
        return value;
      }
    } catch (const std::exception & error) {
      keep_error(name, error);
    }
    return std::nullopt;
  }

  static rcl_interfaces::msg::ParameterDescriptor describe(const std::string & description);
  static std::invalid_argument not_set(const std::string & name, const std::string & file);
  void keep_error(const std::string & name, const std::exception & error);

  const MessageSpec * heartbeat_message(const std::string & class_name) const;
  void declare_all();
  void declare_settings();
  void declare_devices();
  void declare_classes();
  void declare_heartbeat(const std::string & key, const std::string & class_name);

  rclcpp_lifecycle::LifecycleNode & node_;
  std::vector<std::string> names_;
  DriverSettings settings_;
  std::string set_boards_service_;
  std::string diagnostics_topic_;
  bool autostart_{};
  std::string parameter_error_;
  std::vector<DeviceSpec> devices_;
  std::vector<ClassSpec> classes_;
  std::string unknown_at_start_;
  std::set<std::string> stopped_at_start_;
  std::map<std::string, HeartbeatClass> heartbeat_classes_;  // by class name
};

}  // namespace rover_can
