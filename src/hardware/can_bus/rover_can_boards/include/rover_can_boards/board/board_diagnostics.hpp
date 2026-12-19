// The diagnostics status of a board node: what it counts and what its heartbeat says. Needs
// rclcpp's message types only.
#pragma once

#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rover_can_boards/board/board_counts.hpp"
#include "rover_can_boards/heartbeat/heartbeat_check.hpp"

namespace rover_can_boards
{

// The unit of one field of a frame: "<side>.<frame>.<field>" and the unit the board uses.
using FieldUnit = std::pair<std::string, std::string>;

// The one status of a board node, named `<node>: <board>`, ok while the heartbeat is ready and
// warn otherwise. Its keys come in the groups `heartbeat.*`, `rx.*`, `tx.*` and `brake.*`, and a
// unit is `<side>.unit.<frame>.<field>`; the README lists every key.
//
// Example:
//   BoardCounts counts;
//   const auto status = BoardDiagnostics::status(
//     "fr_board", "fr", "stm32", counts, report, false, false, units);
//   // status.level == DiagnosticStatus::WARN while report.ready is false
class BoardDiagnostics
{
public:
  static diagnostic_msgs::msg::DiagnosticStatus status(
    const std::string & node, const std::string & board, const std::string & kind,
    const BoardCounts & counts, const HeartbeatReport & report, bool brake,
    bool waiting_for_zero, const std::vector<FieldUnit> & units);
};

}  // namespace rover_can_boards
