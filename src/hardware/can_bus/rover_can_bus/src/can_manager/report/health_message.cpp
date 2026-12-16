#include "rover_can_bus/can_manager/report/health_message.hpp"

#include <cinttypes>
#include <cstdio>

#include "rover_msgs/msg/board_health.hpp"
#include "rover_msgs/msg/can_type_stats.hpp"

namespace rover_can_bus
{
namespace
{

using rover_msgs::msg::BoardHealth;
using rover_msgs::msg::CanHealth;

std::string bus_state(const HealthSources & in)
{
  const Bus * bus = in.listener.bus();
  if (!bus) {
    return "not connected";
  }
  if (bus->bus_off() || (in.driver_alive && in.driver.bus_off)) {
    return "bus off";
  }
  const int level = bus->error_level();
  return level == 2 ? "error passive" : level == 1 ? "error warning" : "ok";
}

}  // namespace

CanHealth HealthMessage::build(const HealthSources & in)
{
  const double time = in.time;
  const auto age = [time](double last) {
      return static_cast<float>(last < 0.0 ? -1.0 : time - last);
    };
  const Bus * bus_in = in.listener.bus();
  CanHealth out;
  out.header.stamp = in.stamp;
  out.connected = bus_in != nullptr;
  out.bus_state = bus_state(in);
  const BusCounts & bus = in.monitor.bus();
  out.bus_load = static_cast<float>(bus.load);
  out.frames = bus.frames;
  out.bytes = bus.bytes;
  out.unknown_ids = bus.unknown_ids;
  out.unknown_can_ids.assign(bus.unknown_can_ids.begin(), bus.unknown_can_ids.end());
  if (bus_in) {
    out.other_frames = bus_in->other_frames();
    out.error_frames = bus_in->error_frames();
    out.kernel_dropped = bus_in->dropped();
  }
  out.driver_alive = in.driver_alive;
  out.driver_status = out.driver_alive ? in.driver.status : "no diagnostics from the driver";
  out.driver_kernel_dropped = in.driver.kernel_dropped;
  out.driver_send_failed = in.driver.send_failed;
  out.driver_refused = in.driver.refused;
  out.adapter_lost = in.driver.adapter_lost;
  for (std::size_t i = 0; i < in.monitor.boards().size(); ++i) {
    const BoardState & board = in.monitor.boards()[i];
    BoardHealth item;
    item.name = board.spec.name;
    item.node_id = static_cast<uint8_t>(board.spec.node_id);
    item.state = static_cast<uint8_t>(board.health);
    item.reason = board.reason;
    item.since = in.since[i];
    item.rx_frames = board.rx.frames;
    item.rx_bytes = board.rx.bytes;
    item.tx_frames = board.tx.frames;
    item.tx_bytes = board.tx.bytes;
    item.rx_rate = static_cast<float>(board.rx.rate);
    item.tx_rate = static_cast<float>(board.tx.rate);
    item.last_age = age(board.rx.last);
    item.longest_gap = static_cast<float>(board.rx.longest_gap);
    item.heartbeat_delay = static_cast<float>(board.heartbeat_delay);
    item.wrong_heartbeats = board.wrong_heartbeats;
    item.unknown_types = board.unknown_types;
    item.wrong_lengths = board.wrong_lengths;
    for (const auto & [type, tally] : board.types) {
      rover_msgs::msg::CanTypeStats stats;
      stats.name = type.name;
      stats.type = static_cast<uint8_t>(type.type);
      stats.sent = type.sent;
      stats.frames = tally.frames;
      stats.bytes = tally.bytes;
      stats.rate = static_cast<float>(tally.rate);
      stats.last_age = age(tally.last);
      stats.longest_gap = static_cast<float>(tally.longest_gap);
      item.types.push_back(stats);
    }
    item.decoder = in.decoders.text(board.spec.name, time, in.driver_timeout);
    out.boards.push_back(item);
  }
  return out;
}

std::string HealthMessage::bus_line(const CanHealth & health, const std::string & channel)
{
  char text[512];
  std::snprintf(
    text, sizeof(text),
    "bus %s: %s, load %.1f %%, frames %" PRIu64 ", unknown ids %" PRIu64 ", "
    "error frames %" PRIu64 "; driver: %s, "
    "kernel drops %" PRIu64 ", send failures %" PRIu64 ", refused %" PRIu64,
    channel.c_str(), health.bus_state.c_str(), 100.0 * health.bus_load,
    static_cast<uint64_t>(health.frames),
    static_cast<uint64_t>(health.unknown_ids),
    static_cast<uint64_t>(health.error_frames), health.driver_status.c_str(),
    static_cast<uint64_t>(health.driver_kernel_dropped),
    static_cast<uint64_t>(health.driver_send_failed),
    static_cast<uint64_t>(health.driver_refused));
  return text;
}

}  // namespace rover_can_bus
