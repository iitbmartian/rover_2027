// Which parameters of a board node are live and which restart its parts, and the check of each.
// Needs rclcpp.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/parameters/parameter_entry.hpp"

namespace rover_can_boards
{

// Live, applied at once: diagnostics_rate, health_period, heartbeat.period, heartbeat.timeout,
// restart_delay, trace.direction, trace.throttle and event_log_size.
//
// Restart, rebuilt restart_delay seconds after the first change: board, node_id, every topic and
// service name, every depth, accept_commands, heartbeat.reply, heartbeat.request,
// heartbeat.value_max, status.*, ready.*, rx_frames and tx_frames, and every rx.* and tx.* frame
// and field rule.
//
// Each check refuses a wrong value with the reason: NaN, a negative number, a number out of its
// range, a word that is not allowed, a list of the wrong shape. A name that is no row of the table
// has no kind, and build() refuses it.
//
// Example (inside the node's constructor, after BoardParameters):
//   const auto entries = BoardParameterTable::build(parameters_.names());
//   entries[0].kind;    // ParameterKind::kLive or kRestart
//   entries[0].check(rclcpp::ParameterValue(-1.0));   // "diagnostics_rate: -1.000000 is not ..."
class BoardParameterTable
{
public:
  // One entry for each distinct name. Throws std::invalid_argument naming a parameter that has no
  // row.
  static std::vector<rover_can_bus::ParameterEntry> build(const std::vector<std::string> & names);
};

}  // namespace rover_can_boards
