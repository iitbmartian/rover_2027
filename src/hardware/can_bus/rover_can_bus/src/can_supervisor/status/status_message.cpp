// HealthMessage, StatusRows and StatusArray: readings and rows in and out of ROS messages.
#include "rover_can_bus/can_supervisor/status/status_message.hpp"

#include <cstdint>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "rover_msgs/msg/board_health.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

using diagnostic_msgs::msg::DiagnosticStatus;
using rover_msgs::msg::BoardHealth;

std::string state_name(uint8_t state)
{
  switch (state) {
    case BoardHealth::HEALTHY:
      return "healthy";
    case BoardHealth::UNHEALTHY:
      return "unhealthy";
    case BoardHealth::LOST:
      return "lost";
    case BoardHealth::STOPPED:
      return "stopped";
    default:
      return "unknown";
  }
}

BoardReading board_reading(const BoardHealth & board, double now_seconds)
{
  const double since = board.since.sec + board.since.nanosec * 1e-9;
  BoardReading reading;
  reading.name = board.name;
  reading.state = state_name(board.state);
  reading.node_id = board.node_id;
  reading.reason = board.reason;
  reading.in_state = since > 0.0 ? now_seconds - since : -1.0;
  reading.rx_rate = board.rx_rate;
  reading.last_age = board.last_age;
  reading.heartbeat_delay = board.heartbeat_delay;
  return reading;
}

uint8_t status_level(Level level)
{
  switch (level) {
    case Level::kOk:
      return DiagnosticStatus::OK;
    case Level::kWarn:
      return DiagnosticStatus::WARN;
    default:
      return DiagnosticStatus::ERROR;
  }
}

Level row_level(uint8_t level)
{
  if (level == DiagnosticStatus::OK) {
    return Level::kOk;
  }
  return level == DiagnosticStatus::WARN ? Level::kWarn : Level::kError;
}

}  // namespace

HealthReading HealthMessage::reading(
  const rover_msgs::msg::CanHealth & message, double now_seconds)
{
  HealthReading reading;
  reading.connected = message.connected;
  reading.bus_state = message.bus_state;
  reading.bus_load = message.bus_load;
  reading.driver_alive = message.driver_alive;
  reading.driver_status = message.driver_status;
  reading.unknown_ids = message.unknown_ids;
  reading.error_frames = message.error_frames;
  for (const BoardHealth & board : message.boards) {
    reading.boards.push_back(board_reading(board, now_seconds));
  }
  return reading;
}

std::vector<Row> StatusRows::of(const diagnostic_msgs::msg::DiagnosticArray & array)
{
  std::vector<Row> rows;
  for (const DiagnosticStatus & status : array.status) {
    Values values;
    for (const auto & item : status.values) {
      values.set(item.key, item.value);
    }
    const Level level = row_level(status.level);
    rows.push_back(Row{status.name, level, status.message, values, status.hardware_id});
  }
  return rows;
}

diagnostic_msgs::msg::DiagnosticArray StatusArray::of(
  const std::vector<Row> & rows, const builtin_interfaces::msg::Time & stamp)
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = stamp;
  for (const Row & row : rows) {
    DiagnosticStatus status;
    status.name = row.name;
    status.hardware_id = row.hardware_id;
    status.level = status_level(row.level);
    status.message = row.message;
    for (const Values::Item & item : row.values.items()) {
      diagnostic_msgs::msg::KeyValue value;
      value.key = item.first;
      value.value = item.second;
      status.values.push_back(value);
    }
    array.status.push_back(status);
  }
  return array;
}

}  // namespace rover_can_bus::supervisor
