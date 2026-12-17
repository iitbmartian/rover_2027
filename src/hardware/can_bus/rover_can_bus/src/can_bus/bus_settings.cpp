#include "rover_can_bus/can_bus/bus_settings.hpp"

#include <cmath>
#include <cstring>

#include "rover_can_bus/board_rules/value_checks.hpp"
#include "rover_can_bus/can_bus/report/frame_trace.hpp"
#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"

namespace rover_can_bus
{
namespace
{

constexpr char kDevice[] = "{device}";

}  // namespace

void check_settings(const DriverSettings & s)
{
  // an interface name has at most 15 characters
  if (s.channel.empty() || s.channel.size() > 15) {
    fail("channel", "'" + s.channel + "' is not an interface name");
  }
  in_range("bitrate", s.bitrate, 1, 1000000);
  in_range("restart_ms", s.restart_ms, 0, kMany);
  in_range("txqueuelen", s.txqueuelen, 1, kMany);
  in_range("irq_priority", s.irq_priority, 0, 99);
  // node_id and type are one byte each in CanFrame, and share the 11 bit id
  in_range("id_shift", s.id_shift, kIdBits - 8, 8);
  positive("command_timeout", s.command_timeout);
  positive("reconnect_period", s.reconnect_period);
  in_range("rx_priority", s.rx_priority, 0, 99);
  in_range("tx_priority", s.tx_priority, 0, 99);
  parse_cpu_list("rx_cpus", s.rx_cpus);
  parse_cpu_list("tx_cpus", s.tx_cpus);
  in_range("rx_buffer", s.rx_buffer, 1, 1 << 30);
  in_range("rx_batch", s.rx_batch, 1, kMany);
  in_range("rx_depth", s.rx_depth, 1, kMany);
  in_range("tx_depth", s.tx_depth, 1, kMany);
  for (const auto * pattern : {&s.rx_topic, &s.tx_topic}) {
    const std::string name = pattern == &s.rx_topic ? "rx_topic" : "tx_topic";
    const auto at = pattern->find(kDevice);
    if (at == std::string::npos || pattern->find(kDevice, at + 1) != std::string::npos) {
      fail(name, "'" + *pattern + "' must contain " + kDevice + " once");
    }
  }
  if (s.rx_topic == s.tx_topic) {
    fail("tx_topic", "is the same as rx_topic");
  }
  in_range("event_queue", s.event_queue, 1, kMany);
  positive("silent_after", s.silent_after);
  positive("diagnostics_rate", s.diagnostics_rate);
  in_range("diagnostics_depth", s.diagnostics_depth, 1, kMany);
  positive("retry_pause", s.retry_pause);
  positive("retry_for", s.retry_for);
  positive("report_every", s.report_every);
  positive("safe_retry_every", s.safe_retry_every);
  positive("receive_wait", s.receive_wait);
  positive("link_wait", s.link_wait);
  positive("send_tick_min", s.send_tick_min);
  positive("send_tick_max", s.send_tick_max);
  positive("heartbeat_tick", s.heartbeat_tick);
  positive("warn_period", s.warn_period);
  positive("restart_delay", s.restart_delay);
  positive("stats_rate", s.stats_rate);
  in_range("stats_depth", s.stats_depth, 1, kMany);
  in_range("event_log_size", s.event_log_size, 1, kMany);
  if (!FrameTrace::valid_direction(s.trace_direction)) {
    fail("trace.direction", "'" + s.trace_direction + "' is not rx, tx or both");
  }
  if (!std::isfinite(s.trace_throttle) || s.trace_throttle < 0.0 || s.trace_throttle > 1e6) {
    fail("trace.throttle", std::to_string(s.trace_throttle) + " is not in 0 to 1e6");
  }
}

std::string topic_of(const std::string & pattern, const std::string & device)
{
  std::string topic = pattern;
  const auto at = topic.find(kDevice);
  if (at != std::string::npos) {
    topic.replace(at, std::strlen(kDevice), device);
  }
  return topic;
}

}  // namespace rover_can_bus
