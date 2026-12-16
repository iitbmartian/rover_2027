#include "rover_can_bus/can_manager/health/board_lines.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdio>

namespace rover_can_bus
{

std::string board_lines(
  const BusMonitor & monitor, const std::vector<std::string> & wanted, double now)
{
  std::string text;
  for (const auto & board : monitor.boards()) {
    if (!wanted.empty() &&
      std::find(wanted.begin(), wanted.end(), board.spec.name) == wanted.end())
    {
      continue;
    }
    char age[32] = "never";
    if (board.rx.last >= 0.0) {
      std::snprintf(age, sizeof(age), "%.2f s ago", now - board.rx.last);
    }
    char line[256];
    std::snprintf(
      line, sizeof(line),
      "%-9s %-9s rx %" PRIu64 " (%.0f/s), tx %" PRIu64 " (%.0f/s), heard %s, gap %.2f s, "
      "bad %" PRIu64 ": ",
      board.spec.name.c_str(), health_name(board.health),
      static_cast<uint64_t>(board.rx.frames), board.rx.rate,
      static_cast<uint64_t>(board.tx.frames), board.tx.rate, age,
      board.rx.longest_gap,
      static_cast<uint64_t>(
        board.unknown_types + board.wrong_lengths + board.wrong_heartbeats));
    text += line + board.reason;
    if (board.heartbeat_delay >= 0.0) {
      std::snprintf(line, sizeof(line), " (reply %.1f ms)", board.heartbeat_delay * 1e3);
      text += line;
    }
    text += "\n";
  }
  return text;
}

}  // namespace rover_can_bus
