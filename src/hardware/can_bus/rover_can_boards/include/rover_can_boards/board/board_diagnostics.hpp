// The diagnostics status of a board node: what it counts and what its heartbeat says. Needs
// rclcpp's message types only.
#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rover_can_boards/heartbeat/heartbeat_check.hpp"

namespace rover_can_boards
{

// What a board node has done so far.
struct BoardCounts
{
  uint64_t requests_sent = 0;
  uint64_t replies_seen = 0;   // frames of the heartbeat reply type from the board
  uint64_t frames_seen = 0;    // every frame from the board
  uint64_t frames_decoded = 0;  // data frames that gave a state
  uint64_t frames_refused = 0;  // data frames refused (too short, a field that cannot be read)
  uint64_t commands_sent = 0;
  uint64_t commands_refused = 0;  // a value that does not fit or a frame partly set
  uint64_t brake_frames_sent = 0;
  std::string last_refusal;
};

// The unit of one field of a frame: "<side>.<frame>.<field>" and the unit the board uses.
using FieldUnit = std::pair<std::string, std::string>;

// The one status of a board node, named `<node>: <board>`, as the board nodes before it report.
// The level is warn while the heartbeat is not ready, ok otherwise.
//
// Example:
//   BoardCounts counts;
//   const auto status = BoardDiagnostics::status("fr_board", "fr", "stm32", counts, report, units);
//   // status.level == DiagnosticStatus::WARN while report.ready is false
class BoardDiagnostics
{
public:
  static diagnostic_msgs::msg::DiagnosticStatus status(
    const std::string & node, const std::string & board, const std::string & kind,
    const BoardCounts & counts, const HeartbeatReport & report,
    const std::vector<FieldUnit> & units);
};

}  // namespace rover_can_boards
