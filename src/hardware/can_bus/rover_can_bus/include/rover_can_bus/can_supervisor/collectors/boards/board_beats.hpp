// BoardBeats: the newest heartbeat verdict of each board, from its board node (hw/<board>/health).
#pragma once

#include <map>
#include <string>

#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// What a board node says of its board's heartbeat.
struct BoardBeat
{
  bool ready = false;   ///< replies come right and in time and every ready rule holds
  std::string reason;   ///< why not ready, empty when ready
  double delay = -1.0;  ///< s from request to reply, -1: not measured
};

/// Puts the heartbeat verdicts of the boards into a HealthReading. Used by the supervisor node.
/**
 * A board whose frames arrive (state healthy) but whose heartbeat is not ready becomes unhealthy
 * with the node's reason. A verdict older than the timeout counts as not ready, so a board node that
 * died does not leave its last "ready" standing. Any other state stays as the manager judged it. A
 * board without a verdict is left as it is. Times are seconds of a steady clock.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::BoardBeats beats(2.0);
 * beats.take("fr", {false, "no heartbeat for more than 0.2 s", -1.0}, 10.0);
 * rover_can_bus::supervisor::HealthReading reading;
 * reading.boards.push_back({"fr", "healthy"});
 * const auto judged = beats.apply(reading, 10.5);
 * EXPECT_EQ(judged.boards[0].state, "unhealthy");
 * \endcode
 */
class BoardBeats
{
public:
  /// A verdict that is older than `timeout` seconds is not ready.
  explicit BoardBeats(double timeout = 2.0)
  : timeout_(timeout) {}

  /// New timeout, from the next apply() on.
  void set_timeout(double timeout) {timeout_ = timeout;}

  /// The newest verdict of `board`, taken at `now`.
  void take(const std::string & board, const BoardBeat & beat, double now);

  /// Forgets every verdict.
  void clear();

  /// `reading` at `now` with the delay and the verdict of every board that has one.
  HealthReading apply(HealthReading reading, double now) const;

private:
  struct Taken
  {
    BoardBeat beat;
    double at = 0.0;
  };

  double timeout_;
  std::map<std::string, Taken> beats_;
};

}  // namespace rover_can_bus::supervisor
