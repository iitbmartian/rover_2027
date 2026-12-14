#include "rover_can_bus/can_bus/report/driver_dump.hpp"

#include <cstdio>
#include <string>
#include <vector>

#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"

namespace rover_can_bus
{
namespace
{

std::string number(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%g", value);
  return text;
}

std::string names(const std::vector<std::string> & list)
{
  std::string out;
  for (const std::string & item : list) {
    out += (out.empty() ? "" : ",") + item;
  }
  return out.empty() ? "none" : out;
}

void line(std::string & out, const std::string & key, const std::string & value)
{
  out += "  " + key + " " + value + "\n";
}

void count(std::string & out, const std::string & key, uint64_t value)
{
  line(out, key, std::to_string(value));
}

std::string cpus(const std::vector<int64_t> & list)
{
  std::string out;
  for (const int64_t cpu : list) {
    out += (out.empty() ? "" : ",") + std::to_string(cpu);
  }
  return out.empty() ? "none" : out;
}

void settings_text(std::string & out, const DriverSettings & s)
{
  out += "settings:\n";
  line(out, "channel", s.channel);
  line(out, "bitrate", std::to_string(s.bitrate));
  line(out, "id_shift", std::to_string(s.id_shift));
  line(out, "command_timeout", number(s.command_timeout));
  line(out, "reconnect_period", number(s.reconnect_period));
  line(out, "silent_after", number(s.silent_after));
  line(out, "rx_priority", std::to_string(s.rx_priority));
  line(out, "tx_priority", std::to_string(s.tx_priority));
  line(out, "rx_cpus", cpus(s.rx_cpus));
  line(out, "tx_cpus", cpus(s.tx_cpus));
  line(out, "rx_batch", std::to_string(s.rx_batch));
  line(out, "rx_timing", s.rx_timing ? "on" : "off");
  line(out, "rx_depth", std::to_string(s.rx_depth));
  line(out, "tx_depth", std::to_string(s.tx_depth));
  line(out, "event_queue", std::to_string(s.event_queue));
  line(out, "diagnostics_rate", number(s.diagnostics_rate));
  line(out, "stats_rate", number(s.stats_rate));
  line(out, "event_log_size", std::to_string(s.event_log_size));
  line(out, "trace.boards", names(s.trace_boards));
  line(out, "trace.direction", s.trace_direction);
  line(out, "trace.throttle", number(s.trace_throttle));
}

void state_text(std::string & out, const DumpInput & in)
{
  out += "state:\n";
  if (!in.running) {
    line(out, "driver", "not running");
    return;
  }
  const DriverStats & s = in.stats;
  line(out, "connected", s.connected ? "yes" : "no");
  line(out, "bus_off", s.bus_off ? "yes" : "no");
  line(out, "rx cpus", cpu_list_text(s.rx_cpus).empty() ? "none" : cpu_list_text(s.rx_cpus));
  line(out, "tx cpus", cpu_list_text(s.tx_cpus).empty() ? "none" : cpu_list_text(s.tx_cpus));
  out += "counters:\n";
  count(out, "received", s.received);
  count(out, "sent", s.sent);
  count(out, "send_failed", s.send_failed);
  count(out, "events_refused", s.events_refused);
  count(out, "replaced", s.replaced);
  count(out, "reconnects", s.reconnects);
  count(out, "kernel_dropped", s.kernel_dropped);
  count(out, "error_frames", s.error_frames);
  count(out, "callback_errors", s.callback_errors);
  count(out, "refused_stopped", s.refused_stopped);
  count(out, "ignored_stopped", s.ignored_stopped);
  line(
    out, "tx latency us p50/p99/max",
    number(s.tx.latency_us_p50) + "/" + number(s.tx.latency_us_p99) + "/" +
    number(s.tx.latency_us_max));
  line(out, "tx queue wait us p99", number(s.tx.queue_wait_us_p99));
}

void boards_text(std::string & out, const DumpInput & in)
{
  out += "boards:\n";
  if (in.boards.empty()) {
    out += "  none\n";
    return;
  }
  for (const DumpBoard & board : in.boards) {
    const BoardStats & c = board.counts;
    out += "  " + board.name + " (node " + std::to_string(board.node_id) + ")" +
      (board.stopped ? " stopped" : "") + ": rx " + std::to_string(c.rx_frames) + ", sent " +
      std::to_string(c.sent) + ", replaced " + std::to_string(c.replaced) + ", refused " +
      std::to_string(c.refused_wrong_node) + " wrong node, " +
      std::to_string(c.refused_not_in_class) + " not in class, " +
      std::to_string(c.refused_wrong_length) + " wrong length, " +
      std::to_string(c.refused_stopped) + " stopped, " + std::to_string(c.refused_queue_full) +
      " queue full, safe frames " + std::to_string(c.safe_frames) + ", heartbeats " +
      std::to_string(c.heartbeats) + "\n";
  }
}

void events_text(std::string & out, const DumpInput & in)
{
  out += "recent events, newest last:\n";
  if (in.events.empty()) {
    out += "  none\n";
    return;
  }
  for (const LoggedEvent & event : in.events) {
    char age[32];
    std::snprintf(
      age, sizeof(age), "%.1f", static_cast<double>(in.now_ns - event.time_ns) * 1e-9);
    out += "  " + std::string(age) + " s ago: " + event.text +
      (event.times > 1 ? " (x" + std::to_string(event.times) + ")" : "") + "\n";
  }
}

}  // namespace

std::string DriverDump::render(const DumpInput & input)
{
  std::string out = input.node + ": " + input.state + "\n";
  settings_text(out, input.settings);
  state_text(out, input);
  boards_text(out, input);
  events_text(out, input);
  return out;
}

}  // namespace rover_can_bus
