#include "rover_can_bus/can_bus/report/bus_stats_message.hpp"

#include <algorithm>
#include <limits>
#include <string>
#include <vector>

#include "rover_msgs/msg/can_board_stats.hpp"

namespace rover_can_bus
{
namespace
{

uint32_t whole_us(double microseconds)
{
  return static_cast<uint32_t>(
    std::clamp(microseconds, 0.0, static_cast<double>(std::numeric_limits<uint32_t>::max())));
}

}  // namespace

rover_msgs::msg::CanBusStats BusStatsMessage::build(
  const std::string & bus, const DriverStats & stats, uint64_t adapter_lost, uint8_t error_level,
  const std::vector<BoardName> & boards)
{
  rover_msgs::msg::CanBusStats out;
  out.bus = bus;
  out.connected = stats.connected;
  out.bus_off = stats.bus_off;
  out.error_level = error_level;
  out.received = stats.received;
  out.sent = stats.sent;
  out.send_failed = stats.send_failed;
  out.replaced = stats.replaced;
  out.reconnects = stats.reconnects;
  out.kernel_dropped = stats.kernel_dropped;
  out.adapter_lost = adapter_lost;
  out.error_frames = stats.error_frames;
  out.rx_publish_us_p50 = whole_us(stats.rx.on_frame_us_p50);
  out.rx_publish_us_p99 = whole_us(stats.rx.on_frame_us_p99);
  out.rx_publish_us_max = whole_us(stats.rx.on_frame_us_max);
  out.rx_gap_us_p99 = whole_us(stats.rx.gap_us_p99);
  out.tx_latency_us_p50 = whole_us(stats.tx.latency_us_p50);
  out.tx_latency_us_p99 = whole_us(stats.tx.latency_us_p99);
  out.tx_latency_us_max = whole_us(stats.tx.latency_us_max);
  out.queue_wait_us_p99 = whole_us(stats.tx.queue_wait_us_p99);
  for (const auto & entry : stats.boards) {
    out.refused += entry.second.refused();
  }
  for (const BoardName & board : boards) {
    const auto found = stats.boards.find(board.node_id);
    const BoardStats counts = found == stats.boards.end() ? BoardStats() : found->second;
    rover_msgs::msg::CanBoardStats row;
    row.name = board.name;
    row.node_id = board.node_id;
    row.rx_frames = counts.rx_frames;
    row.sent = counts.sent;
    row.replaced = counts.replaced;
    row.refused_wrong_node = counts.refused_wrong_node;
    row.refused_not_in_class = counts.refused_not_in_class;
    row.refused_wrong_length = counts.refused_wrong_length;
    row.refused_stopped = counts.refused_stopped;
    row.refused_queue_full = counts.refused_queue_full;
    row.safe_frames = counts.safe_frames;
    row.heartbeats = counts.heartbeats;
    out.boards.push_back(row);
  }
  return out;
}

}  // namespace rover_can_bus
