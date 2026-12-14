#include "rover_can_bus/can_manager/report/health_diagnostics.hpp"

#include <cstdio>

#include "rover_can_bus/can_manager/health/board_state.hpp"
#include "rover_msgs/msg/board_health.hpp"

namespace rover_can_bus
{
namespace
{

using diagnostic_msgs::msg::DiagnosticStatus;
using rover_msgs::msg::BoardHealth;

std::string number(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.3f", value);
  return text;
}

void add(DiagnosticStatus & status, const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = value;
  status.values.push_back(item);
}

}  // namespace

diagnostic_msgs::msg::DiagnosticArray HealthDiagnostics::build(
  const rover_msgs::msg::CanHealth & health, const std::string & node_name,
  const std::string & channel, uint64_t driver_replaced)
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = health.header.stamp;
  DiagnosticStatus bus;
  bus.name = node_name + ": bus";
  bus.hardware_id = channel;
  bus.level = !health.connected || health.bus_state == "bus off" || !health.driver_alive ?
    DiagnosticStatus::ERROR :
    health.bus_state != "ok" ? DiagnosticStatus::WARN : DiagnosticStatus::OK;
  bus.message = !health.connected || health.bus_state != "ok" ? health.bus_state :
    !health.driver_alive ? health.driver_status : "ok";
  add(bus, "load", number(health.bus_load));
  add(bus, "frames", std::to_string(health.frames));
  add(bus, "unknown_ids", std::to_string(health.unknown_ids));
  add(bus, "error_frames", std::to_string(health.error_frames));
  add(bus, "kernel_dropped", std::to_string(health.kernel_dropped));
  // latest wins, the driver's count
  add(bus, "driver_replaced", std::to_string(driver_replaced));
  array.status.push_back(bus);
  for (const auto & board : health.boards) {
    DiagnosticStatus status;
    status.name = node_name + ": " + board.name;
    status.hardware_id = board.name;
    status.level = board.state == BoardHealth::LOST || board.state == BoardHealth::UNHEALTHY ?
      DiagnosticStatus::ERROR :
      board.state == BoardHealth::HEALTHY || board.state == BoardHealth::STOPPED ?
      DiagnosticStatus::OK : DiagnosticStatus::WARN;
    status.message = std::string(health_name(static_cast<Health>(board.state))) + ": " +
      board.reason;
    add(status, "rx_rate", number(board.rx_rate));
    add(status, "tx_rate", number(board.tx_rate));
    add(status, "last_age", number(board.last_age));
    add(status, "longest_gap", number(board.longest_gap));
    add(status, "heartbeat_delay", number(board.heartbeat_delay));
    add(status, "wrong_heartbeats", std::to_string(board.wrong_heartbeats));
    add(status, "unknown_types", std::to_string(board.unknown_types));
    add(status, "wrong_lengths", std::to_string(board.wrong_lengths));
    array.status.push_back(status);
  }
  return array;
}

}  // namespace rover_can_bus
