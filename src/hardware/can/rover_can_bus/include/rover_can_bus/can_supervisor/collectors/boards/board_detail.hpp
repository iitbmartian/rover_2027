// BoardDetail: the report on one board's frames: rates, reply fields and the decoded values.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/boards/board_plans.hpp"
#include "rover_can_bus/can_supervisor/collectors/boards/board_seen.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// Settings of the board collector. See the example of BoardCollector.
struct BoardOptions
{
  double rate_window = 0.0;     ///< s over which rates are measured
  double rate_fraction = 0.0;   ///< a rate below this share of the expected one is a warning
  double latency_warn = 0.0;    ///< s from heartbeat request to reply
  double restart_window = 0.0;  ///< s a restart counts as recent
};

/// Judges what one board's frames showed. Used by BoardCollector::detail, whose example shows it.
/**
 * It warns of a rate below its fraction of the class's period, a slow heartbeat reply, or a
 * config_hash that is not the launch's. The values are the rates, the reply fields, the sequence
 * lag, the recent restarts and every decoded field with its minimum and maximum since start.
 */
class BoardDetail
{
public:
  explicit BoardDetail(BoardOptions options);

  /// The report of `seen`; it drops arrival times older than the rate window.
  Report of(
    const BoardPlan & plan, BoardSeen & seen, const std::string & state, double heartbeat_delay,
    double now, int64_t restarts) const;

private:
  void rates(
    const BoardPlan & plan, BoardSeen & seen, const std::string & state, double now,
    std::vector<Finding> & findings, Values & values) const;
  void latency(double delay, std::vector<Finding> & findings, Values & values) const;
  static void reply(
    const BoardPlan & plan, const BoardSeen & seen, std::vector<Finding> & findings,
    Values & values);
  static void ranges(const BoardPlan & plan, const BoardSeen & seen, Values & values);

  BoardOptions options_;
};

}  // namespace rover_can_bus::supervisor
