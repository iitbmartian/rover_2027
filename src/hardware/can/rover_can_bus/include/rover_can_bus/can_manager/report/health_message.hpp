// The CanHealth message built from what the manager knows, and its one-line text. Needs the
// message types, nothing is published here.
#pragma once

#include <string>
#include <vector>

#include "rclcpp/time.hpp"
#include "rover_can_bus/can_manager/health/bus_monitor.hpp"
#include "rover_can_bus/can_manager/listen/bus_listener.hpp"
#include "rover_can_bus/can_manager/listen/driver_report.hpp"
#include "rover_msgs/msg/can_health.hpp"

namespace rover_can_bus
{

// Everything one health message is made of. The references stay valid for the call.
struct HealthSources
{
  const BusMonitor & monitor;
  const BusListener & listener;
  const DriverView & driver;
  bool driver_alive;
  const DecoderNotes & decoders;
  double driver_timeout;                    // s: older notes of the decoders are left out
  const std::vector<rclcpp::Time> & since;  // of each board's health
  double time;                              // steady seconds
  rclcpp::Time stamp;                       // for the header
};

// Builds the message.
//
// Example:
//   const CanHealth health = HealthMessage::build(
//     {monitor, listener, driver, alive, notes, timeout, since, steady_now(), now()});
//   publisher->publish(health);
//   RCLCPP_INFO(logger, "%s", HealthMessage::bus_line(health, channel).c_str());
class HealthMessage
{
public:
  static rover_msgs::msg::CanHealth build(const HealthSources & sources);

  // The state of the bus and the driver in one line, the head of the status command.
  static std::string bus_line(
    const rover_msgs::msg::CanHealth & health, const std::string & channel);
};

}  // namespace rover_can_bus
