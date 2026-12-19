#include "rover_can_boards/debug/board_dump.hpp"

#include <cmath>
#include <cstdio>
#include <string>

namespace rover_can_boards
{
namespace
{

void line(std::string & out, const std::string & key, const std::string & value)
{
  out += "  " + key + " " + value + "\n";
}

std::string number(double value)
{
  if (!std::isfinite(value)) {
    return "none";
  }
  char text[32];
  std::snprintf(text, sizeof(text), "%.4f", value);
  return text;
}

std::string count(uint64_t value)
{
  return std::to_string(value);
}

std::string text_or_none(const std::string & text)
{
  return text.empty() ? "none" : text;
}

void heartbeat_text(std::string & out, const HeartbeatReport & r)
{
  out += "heartbeat:\n";
  line(out, "verdict", r.ready ? "ready" : "not ready: " + r.reason);
  line(out, "delay s", number(r.delay));
  line(out, "last_age s", number(r.last_age));
  line(out, "wrong_replies", count(r.wrong_replies));
  line(out, "restarted", r.restarted < 0 ? "unknown" : (r.restarted ? "yes" : "no"));
  const std::string version = r.protocol_version < 0 ? "none" : std::to_string(r.protocol_version);
  line(out, "protocol_version", version);
  line(out, "config_hash", r.config_hash < 0 ? "none" : std::to_string(r.config_hash));
  std::string flags;
  for (const std::string & flag : r.flags) {
    flags += (flags.empty() ? "" : ",") + flag;
  }
  line(out, "flags", text_or_none(flags));
}

void counters_text(std::string & out, const DumpInput & in)
{
  const BoardCounts & c = in.counts;
  out += "counters:\n";
  line(out, "requests_sent", count(c.requests_sent));
  line(out, "replies_seen", count(c.replies_seen));
  line(out, "frames_seen", count(c.frames_seen));
  line(out, "decoded", count(c.frames_decoded));
  line(out, "states published", count(c.states_published));
  line(out, "refused", count(c.frames_refused));
  line(out, "commands_sent", count(c.commands_sent));
  line(out, "commands_refused", count(c.commands_refused));
  line(out, "frames_sent", count(c.frames_sent));
  out += "brake:\n";
  line(out, "engaged", in.brake ? "yes" : "no");
  line(out, "frames_sent", count(c.brake_frames_sent));
  out += "restart:\n";
  line(out, "restarts", count(c.restarts));
  line(out, "frames_sent", count(c.stop_frames_sent));
  line(out, "waiting_for_zero", in.waiting_for_zero ? "yes" : "no");
  out += "last refusals:\n";
  line(out, "rx", text_or_none(c.last_rx_refusal));
  line(out, "tx", text_or_none(c.last_tx_refusal));
}

void events_text(std::string & out, const DumpInput & in)
{
  out += "recent events, newest last:\n";
  if (in.events.empty()) {
    out += "  none\n";
    return;
  }
  for (const rover_can_bus::LoggedEvent & event : in.events) {
    char age[32];
    std::snprintf(
      age, sizeof(age), "%.1f", static_cast<double>(in.now_ns - event.time_ns) * 1e-9);
    out += "  " + std::string(age) + " s ago: " + event.text +
      (event.times > 1 ? " (x" + std::to_string(event.times) + ")" : "") + "\n";
  }
}

}  // namespace

std::string BoardDump::render(const DumpInput & input)
{
  std::string out = input.node + " (" + input.kind + "), board " + input.board + "\n";
  out += "settings:\n";
  for (const auto & [key, value] : input.settings) {
    line(out, key, value);
  }
  heartbeat_text(out, input.report);
  counters_text(out, input);
  events_text(out, input);
  return out;
}

}  // namespace rover_can_boards
