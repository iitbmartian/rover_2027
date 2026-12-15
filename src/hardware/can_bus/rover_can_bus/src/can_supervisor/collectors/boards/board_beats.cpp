// BoardBeats: the heartbeat verdicts of the boards and their effect on a reading.
#include "rover_can_bus/can_supervisor/collectors/boards/board_beats.hpp"

#include <cstdio>
#include <string>
#include <utility>

namespace rover_can_bus::supervisor
{

namespace
{

std::string seconds(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.2g s", value);
  return text;
}

}  // namespace

void BoardBeats::take(const std::string & board, const BoardBeat & beat, double now)
{
  beats_[board] = {beat, now};
}

void BoardBeats::clear()
{
  beats_.clear();
}

HealthReading BoardBeats::apply(HealthReading reading, double now) const
{
  for (BoardReading & board : reading.boards) {
    const auto found = beats_.find(board.name);
    if (found == beats_.end()) {
      continue;
    }
    const bool stale = now - found->second.at > timeout_;
    const BoardBeat & beat = found->second.beat;
    board.heartbeat_delay = stale ? -1.0 : beat.delay;
    if (board.state == "healthy" && (stale || !beat.ready)) {
      board.state = "unhealthy";
      board.reason = stale ? "no report from the board node for more than " + seconds(timeout_) :
        beat.reason;
    }
  }
  return reading;
}

}  // namespace rover_can_bus::supervisor
