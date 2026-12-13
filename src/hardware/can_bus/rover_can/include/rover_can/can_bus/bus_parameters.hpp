// Declares the parameters of the driver node and reads them into DriverSettings, the class and
// device specs and the heartbeat blocks. Needs rclcpp. A value that cannot be read does not stop
// the node from loading: it is kept in error() for configure to refuse, so the node can say why.
#pragma once

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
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
  double period = 0.0;
  int64_t value_max = 0;
  int64_t first_offset = 0;
  std::string first_type = "uint8";
  int64_t second_offset = 1;
  std::string second_type = "uint8";
  int64_t while_type = -1;  // -1: always
  double while_timeout = 0.0;
};

// All parameters of one driver node, declared read-only.
//
// Example (inside the node's constructor):
//   BusParameters parameters(*this);  // declares everything
//   check_settings(parameters.settings());
//   const BusMap map(parameters.settings().id_shift, parameters.classes(), parameters.devices());
//   Heartbeats heartbeats = parameters.build_heartbeats(map);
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

private:
  template<typename T>
  T declare(const std::string & name, const T & fallback, const std::string & description)
  {
    // a wrong type throws: kept for configure, so that the node still loads and can say why
    try {
      if (node_.has_parameter(name)) {  // a name listed twice, reported by configure
        return node_.get_parameter(name).get_value<T>();
      }
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.description = description;
      descriptor.read_only = true;
      return node_.declare_parameter<T>(name, fallback, descriptor);
    } catch (const std::exception & error) {
      const std::string what = name + ": " + error.what();
      RCLCPP_ERROR(node_.get_logger(), "bad parameter %s", what.c_str());
      if (parameter_error_.empty()) {
        parameter_error_ = what;
      }
      return fallback;
    }
  }

  void declare_settings();
  void declare_devices();
  void declare_classes();
  void declare_heartbeat(const std::string & key, const std::string & class_name);

  rclcpp_lifecycle::LifecycleNode & node_;
  DriverSettings settings_;
  std::string set_boards_service_ = "can_bus_can0/set_boards";
  std::string diagnostics_topic_ = "diagnostics";
  bool autostart_ = false;
  std::string parameter_error_;
  std::vector<DeviceSpec> devices_;
  std::vector<ClassSpec> classes_;
  std::string unknown_at_start_;
  std::set<std::string> stopped_at_start_;
  std::map<std::string, HeartbeatClass> heartbeat_classes_;  // by class name
};

}  // namespace rover_can
