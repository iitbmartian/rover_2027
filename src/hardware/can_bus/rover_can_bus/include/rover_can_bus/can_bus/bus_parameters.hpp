// Declares the parameters of the driver node and reads them into DriverSettings, the class and
// device specs. Needs rclcpp. A value that cannot be read does not stop
// the node from loading: it is kept in error() for configure to refuse, so the node can say why.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/parameter_value.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_can_bus/board_rules/board_specs.hpp"
#include "rover_can_bus/board_rules/bus_map.hpp"
#include "rover_can_bus/can_bus/bus_settings.hpp"
#include "rover_can_bus/parameters/parameter_reader.hpp"

namespace rover_can_bus
{

// All parameters of one driver node. A parameter that is not set stops the node
// with std::invalid_argument naming it and the file of configs/can that holds it. An unset optional
// one is empty: rx_cpus, tx_cpus, start_boards, a board's tx_depth (the tx_depth of the driver then
// holds), a message's safe, at_start and cancels, and the tx messages of a class.
//
// Example (inside the node's constructor):
//   BusParameters parameters(*this);  // declares everything
//   check_settings(parameters.settings());
//   const BusMap map(parameters.settings().id_shift, parameters.classes(), parameters.devices());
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
  const std::string & bus_stats_topic() const {return bus_stats_topic_;}
  const std::string & dump_service() const {return dump_service_;}
  const std::vector<DeviceSpec> & devices() const {return devices_;}
  const std::vector<ClassSpec> & classes() const {return classes_;}

  // The first parameter that could not be read, empty: all were.
  const std::string & error() const {return parameter_error_;}
  // Names of start_boards that are no board, comma separated.
  const std::string & unknown_at_start() const {return unknown_at_start_;}
  // The boards that start_boards leaves stopped.
  const std::set<std::string> & stopped_at_start() const {return stopped_at_start_;}

  // Every name declared so far, for the table of LiveParameters.
  const std::vector<std::string> & names() const {return reader_.names();}

  // Takes a live value into the settings. False when the name is not a
  // live one. The caller guards against the threads that read the settings.
  bool update(const std::string & name, const rclcpp::ParameterValue & value);

  // Reads every value again, after a change. Whatever cannot be read is kept in error().
  void reload();

private:
  // `file` is the file of configs/can that holds the parameter, named when it is not set. A value
  // that cannot be read is kept for configure, so that the node still loads and can say why.
  template<typename T>
  T declare(const std::string & name, const std::string & description, const std::string & file)
  {
    try {
      return reader_.required<T>(name, description, file);
    } catch (const std::exception & error) {
      keep_error(error.what());
      return T{};
    }
  }

  // A parameter that may stay unset: the result is then empty.
  template<typename T>
  std::optional<T> declare_optional(const std::string & name, const std::string & description)
  {
    try {
      return reader_.optional<T>(name, description);
    } catch (const std::exception & error) {
      keep_error(error.what());
    }
    return std::nullopt;
  }

  void keep_error(const std::string & what);

  void declare_all();
  void declare_settings();
  void declare_devices();
  void declare_classes();

  rclcpp_lifecycle::LifecycleNode & node_;
  ParameterReader reader_;
  DriverSettings settings_;
  std::string set_boards_service_;
  std::string diagnostics_topic_;
  std::string bus_stats_topic_;
  std::string dump_service_;
  bool autostart_{};
  std::string parameter_error_;
  std::vector<DeviceSpec> devices_;
  std::vector<ClassSpec> classes_;
  std::string unknown_at_start_;
  std::set<std::string> stopped_at_start_;
};

}  // namespace rover_can_bus
