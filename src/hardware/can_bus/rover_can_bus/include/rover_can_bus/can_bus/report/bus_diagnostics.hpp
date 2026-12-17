// The driver's diagnostics: one DiagnosticStatus with the level and message of BusVerdict and the
// counts of the driver and its boards as key and value pairs. Needs rclcpp message types.
#pragma once

#include <cstdint>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rover_can_bus/can_bus/bus_settings.hpp"
#include "rover_can_bus/can_bus/driver/driver_stats.hpp"
#include "rover_can_bus/can_bus/topics/board_gate_service.hpp"
#include "rover_can_bus/can_bus/topics/board_topics.hpp"

namespace rover_can_bus
{

// Keeps what the last report saw, so that the next one can tell what grew. Call with the node's
// mutex held.
//
// Example (inside the node's report timer):
//   BusDiagnostics diagnostics(get_name(), settings);
//   diagnostics.restart();  // when the driver starts
//   const auto status = driver ?
//     diagnostics.running(driver->stats(), topics, gate, refused, heartbeats_sent) :
//     diagnostics.inactive(gate, error, map_configured);
class BusDiagnostics
{
public:
  // settings: stays valid as long as this object.
  BusDiagnostics(const std::string & node_name, const DriverSettings & settings)
  : name_(node_name), settings_(settings) {}

  // A new driver begins: what it counts starts from zero.
  void restart();

  // No driver: failed (error), not active or not configured.
  diagnostic_msgs::msg::DiagnosticStatus inactive(
    const BoardGateService & gate, const std::string & error, bool configured) const;

  diagnostic_msgs::msg::DiagnosticStatus running(
    const DriverStats & stats, const BoardTopics & topics, const BoardGateService & gate,
    uint64_t refused, uint64_t heartbeats_sent);

private:
  const std::string name_;
  const DriverSettings & settings_;
  uint64_t previous_refused_ = 0;
  uint64_t previous_adapter_lost_ = 0;
  DriverStats previous_;
  int64_t started_ns_ = 0;
  int64_t last_report_ns_ = 0;
};

}  // namespace rover_can_bus
