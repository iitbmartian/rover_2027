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
 * with the node's reason. Any other state stays as the manager judged it. A board without a verdict
 * is left as it is.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::BoardBeats beats;
 * beats.take("fr", {false, "no heartbeat for more than 0.2 s", -1.0});
 * rover_can_bus::supervisor::HealthReading reading;
 * reading.boards.push_back({"fr", "healthy"});
 * const auto judged = beats.apply(reading);
 * EXPECT_EQ(judged.boards[0].state, "unhealthy");
 * \endcode
 */
class BoardBeats
{
public:
  /// The newest verdict of `board`.
  void take(const std::string & board, const BoardBeat & beat);

  /// Forgets every verdict.
  void clear();

  /// `reading` with the delay and the verdict of every board that has one.
  HealthReading apply(HealthReading reading) const;

private:
  std::map<std::string, BoardBeat> beats_;
};

}  // namespace rover_can_bus::supervisor
