// The text the dump service of a board node answers: settings, heartbeat verdict and timings,
// counters, brake, last refusals and recent events. No ROS.
#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_boards/board/board_counts.hpp"
#include "rover_can_boards/heartbeat/heartbeat_check.hpp"
#include "rover_can_bus/can_bus/report/event_log.hpp"

namespace rover_can_boards
{

struct DumpInput
{
  std::string node;
  std::string board;
  std::string kind;
  std::vector<std::pair<std::string, std::string>> settings;  // in the order they are shown
  HeartbeatReport report;
  BoardCounts counts;
  bool brake = false;
  bool waiting_for_zero = false;  // after a restart, until a zero command arrives
  std::vector<rover_can_bus::LoggedEvent> events;  // oldest first
  int64_t now_ns = 0;
};

// Example:
//   DumpInput input;
//   input.node = "fr_board";
//   input.settings = {{"node_id", "1"}};
//   const std::string text = BoardDump::render(input);
//   // "fr_board (stm32), board fr\nsettings:\n  node_id 1\nheartbeat:\n  ..."
class BoardDump
{
public:
  static std::string render(const DumpInput & input);
};

}  // namespace rover_can_boards
