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
  const BoardCounts & counts, const HeartbeatReport & report, const std::vector<FieldUnit> & units)
{
  DiagnosticStatus status;
  status.name = node + ": " + board;
  status.hardware_id = board;
  status.level = report.ready ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
  status.message = report.ready ? "ready" : report.reason;
  add(status, "kind", kind);
  add(status, "requests_sent", std::to_string(counts.requests_sent));
  add(status, "replies_seen", std::to_string(counts.replies_seen));
  add(status, "frames_seen", std::to_string(counts.frames_seen));
  add(status, "wrong_replies", std::to_string(report.wrong_replies));
  add(status, "heartbeat_delay", number(report.delay));
  add(status, "last_age", number(report.last_age));
  add(status, "frames_decoded", std::to_string(counts.frames_decoded));
  add(status, "frames_refused", std::to_string(counts.frames_refused));
  add(status, "commands_sent", std::to_string(counts.commands_sent));
  add(status, "commands_refused", std::to_string(counts.commands_refused));
  add(status, "brake_frames_sent", std::to_string(counts.brake_frames_sent));
  add(status, "last_refusal", counts.last_refusal.empty() ? "none" : counts.last_refusal);
  for (const FieldUnit & unit : units) {
    add(status, "unit " + unit.first, unit.second);
  }
  return status;
}

}  // namespace rover_can_boards
