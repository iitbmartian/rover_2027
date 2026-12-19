#include "rover_can_boards/board/board_diagnostics.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/key_value.hpp"

namespace rover_can_boards
{

namespace
{

using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;

void add(DiagnosticStatus & status, const std::string & key, const std::string & value)
{
  KeyValue item;
  item.key = key;
  item.value = value;
  status.values.push_back(item);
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

}  // namespace

DiagnosticStatus BoardDiagnostics::status(
  const std::string & node, const std::string & board, const std::string & kind,
  const BoardCounts & counts, const HeartbeatReport & report, bool brake,
  bool waiting_for_zero, const std::vector<FieldUnit> & units)
{
  DiagnosticStatus status;
  status.name = node + ": " + board;
  status.hardware_id = board;
  status.level = report.ready ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
  status.message = report.ready ? "ready" : report.reason;
  add(status, "kind", kind);
  add(status, "heartbeat.ready", report.ready ? "yes" : "no");
  add(status, "heartbeat.reason", report.ready ? "none" : report.reason);
  std::string flags;
  for (const std::string & flag : report.flags) {
    flags += (flags.empty() ? "" : ",") + flag;
  }
  add(status, "heartbeat.flags", flags.empty() ? "none" : flags);
  add(status, "heartbeat.protocol_version", std::to_string(report.protocol_version));
  add(status, "heartbeat.config_hash", std::to_string(report.config_hash));
  add(status, "heartbeat.requests_sent", std::to_string(counts.requests_sent));
  add(status, "heartbeat.replies_seen", std::to_string(counts.replies_seen));
  add(status, "heartbeat.wrong_replies", std::to_string(report.wrong_replies));
  add(status, "heartbeat.delay", number(report.delay));
  add(status, "heartbeat.last_age", number(report.last_age));
  add(status, "rx.frames_seen", std::to_string(counts.frames_seen));
  add(status, "rx.decoded", std::to_string(counts.frames_decoded));
  add(status, "rx.states_published", std::to_string(counts.states_published));
  add(status, "rx.refused", std::to_string(counts.frames_refused));
  add(status, "rx.last_refusal", counts.last_rx_refusal.empty() ? "none" : counts.last_rx_refusal);
  add(status, "tx.frames_sent", std::to_string(counts.frames_sent));
  add(status, "tx.commands_sent", std::to_string(counts.commands_sent));
  add(status, "tx.commands_refused", std::to_string(counts.commands_refused));
  add(status, "tx.stop_frames_sent", std::to_string(counts.stop_frames_sent));
  add(status, "tx.restarts", std::to_string(counts.restarts));
  add(status, "tx.waiting_for_zero", waiting_for_zero ? "yes" : "no");
  add(status, "tx.last_refusal", counts.last_tx_refusal.empty() ? "none" : counts.last_tx_refusal);
  add(status, "brake.engaged", brake ? "yes" : "no");
  add(status, "brake.frames_sent", std::to_string(counts.brake_frames_sent));
  for (const FieldUnit & unit : units) {
    const std::size_t dot = unit.first.find('.');
    const std::string side = unit.first.substr(0, dot);
    const std::string rest = dot == std::string::npos ? "" : unit.first.substr(dot + 1);
    add(status, side + ".unit." + rest, unit.second);
  }
  return status;
}

}  // namespace rover_can_boards
