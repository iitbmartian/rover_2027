// Declares the parameters of the manager node and reads them into ManagerSettings. Needs rclcpp.
// A value that cannot be read throws std::invalid_argument whose message starts with its name. A
// parameter that is not set throws one that names it and the file of configs/can that holds it.
#pragma once

#include <cstdint>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/parameter_value.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_can/can_manager/control/controller.hpp"
#include "rover_can/can_manager/health/board_state.hpp"
#include "rover_can/can_manager/listen/bus_listener.hpp"
#include "rover_can/frame/bus.hpp"

namespace rover_can
{

// The values of one manager node, every one read from the parameters.
struct ManagerSettings
{
  SocketOptions socket;
  MonitorOptions monitor;
  std::vector<BoardSpec> boards;
  ControlOptions control;
  ListenOptions listen;
  double reconnect_period{};      // s between attempts to open the bus
  double poll_period{};           // s between reads of the socket
  double publish_rate{};          // Hz of the health topic
  double rate_period{};           // s of a rate window
  std::string driver_node;        // name of the driver, whose diagnostics are listened to
  double driver_timeout{};        // s without diagnostics: driver gone
  std::string get_state_service;
  std::string change_state_service;
  std::string set_boards_service;
  std::string log_dir;            // empty: no log file
  int64_t log_max_bytes{};
  int64_t log_files{};
  double log_warn_period{};       // s between two repeats of the warning about a failed log write
  int64_t health_depth{};         // history of the health topic
  int64_t diagnostics_depth{};    // history of the diagnostics published
  int64_t listen_depth{};         // history of the diagnostics read
  std::string health_topic;
  std::string diagnostics_topic;
  std::string control_service;
  std::string reset_service;
  double restart_delay{};         // s a changed restart value waits for more changes
};

// Reads every parameter in the constructor, and again after a change of a restart value.
//
// Example (inside the node's constructor):
//   const ManagerParameters parameters(*this);
//   const ManagerSettings & settings = parameters.settings();
//   BusMonitor monitor(settings.monitor, settings.boards, steady_now());
class ManagerParameters
{
public:
  explicit ManagerParameters(rclcpp::Node & node);

  const ManagerSettings & settings() const {return settings_;}

  // Every name declared so far, for the table of LiveParameters.
  const std::vector<std::string> & names() const {return names_;}

  // Takes a live value into the settings. False when the name is not a live one.
  bool update(const std::string & name, const rclcpp::ParameterValue & value);

  // Reads every value again. Throws std::invalid_argument as the constructor does, and then the
  // settings stay as they were.
  void reload();

private:
  // `file` is the file of configs/can that holds the parameter, named when it is not set.
  template<typename T>
  T declare(
    const std::string & parameter, const std::string & description, const std::string & file)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    note(parameter);
    try {
      if (node_.has_parameter(parameter)) {
        return node_.get_parameter(parameter).get_value<T>();
      }
      return node_.declare_parameter<T>(parameter, descriptor);
    } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException &) {
      throw not_set(parameter, file);
    } catch (const std::exception & error) {
      throw std::invalid_argument(parameter + ": " + error.what());
    }
  }

  // A parameter that may stay unset: the result is then empty.
  template<typename T>
  std::optional<T> declare_optional(const std::string & parameter, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    note(parameter);
    try {
      if (!node_.has_parameter(parameter)) {
        node_.declare_parameter(parameter, rclcpp::ParameterValue(T{}).get_type(), descriptor);
      }
      T value{};
      if (node_.get_parameter(parameter, value)) {
        return value;
      }
      return std::nullopt;
    } catch (const std::exception & error) {
      throw std::invalid_argument(parameter + ": " + error.what());
    }
  }

  void note(const std::string & parameter) {names_.push_back(parameter);}
  void read();
  static std::invalid_argument not_set(const std::string & parameter, const std::string & file);

  double positive_value(
    const std::string & parameter, const std::string & description, const std::string & file);
  std::vector<BoardSpec> declare_boards();

  rclcpp::Node & node_;
  std::vector<std::string> names_;
  ManagerSettings settings_;
  std::set<std::string> own_heartbeat_timeout_;  // boards that set their own
  std::set<std::string> own_silent_after_;
};

}  // namespace rover_can
