// Declares the parameters of the manager node and reads them into ManagerSettings. Needs rclcpp.
// A value that cannot be read throws std::invalid_argument whose message starts with its name.
#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can/can_manager/control/controller.hpp"
#include "rover_can/can_manager/health/board_state.hpp"
#include "rover_can/frame/bus.hpp"

namespace rover_can
{

// The values of one manager node.
struct ManagerSettings
{
  SocketOptions socket;
  MonitorOptions monitor;
  std::vector<BoardSpec> boards;
  ControlOptions control;
  double reconnect_period = 0.5;  // s between attempts to open the bus
  double poll_period = 0.005;     // s between reads of the socket
  double publish_rate = 2.0;      // Hz of the health topic
  double rate_period = 1.0;       // s of a rate window
  std::string driver_node;        // name of the driver, whose diagnostics are listened to
  double driver_timeout = 2.0;    // s without diagnostics: driver gone
  std::string get_state_service;
  std::string change_state_service;
  std::string set_boards_service;
  std::string log_dir;            // empty: no log file
  int64_t log_max_bytes = 5000000;
  int64_t log_files = 5;
  std::string health_topic;
  std::string diagnostics_topic;
  std::string control_service;
  std::string reset_service;
};

// Reads every parameter once, in the constructor.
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

private:
  template<typename T>
  T declare(const std::string & parameter, const T & fallback, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = true;
    try {
      return node_.declare_parameter<T>(parameter, fallback, descriptor);
    } catch (const std::exception & error) {
      throw std::invalid_argument(parameter + ": " + error.what());
    }
  }

  std::string name(const std::string & parameter, const std::string & fallback)
  {
    return declare(parameter, fallback, "name of a topic or service");
  }

  double positive_value(
    const std::string & parameter, double fallback, const std::string & description);
  std::vector<BoardSpec> declare_boards();

  rclcpp::Node & node_;
  ManagerSettings settings_;
};

}  // namespace rover_can
