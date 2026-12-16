// Judges a board into a Health state from what BusMonitor has seen of it. No ROS, time passed in.
#pragma once

#include <cstdint>

#include "rover_can_bus/can_manager/health/board_state.hpp"

namespace rover_can_bus
{

// A stopped board is not judged. A board never heard or silent for silent_after is lost. One with
// a heartbeat is unhealthy when it misses its heartbeat_timeout. Healthy takes good_before_healthy
// good ones in a row.
//
// Example:
//   const HealthRules rules(3);
//   rules.judge(board, now);  // board.health and board.reason are set
class HealthRules
{
public:
  explicit HealthRules(int64_t good_before_healthy)
  : good_before_healthy_(good_before_healthy) {}

  void judge(BoardState & board, double now) const;

  void set_good_before_healthy(int64_t count) {good_before_healthy_ = count;}

private:
  int64_t good_before_healthy_;
};

}  // namespace rover_can_bus
