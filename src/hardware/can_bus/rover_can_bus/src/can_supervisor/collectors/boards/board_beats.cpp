// BoardBeats: the heartbeat verdicts of the boards and their effect on a reading.
#include "rover_can_bus/can_supervisor/collectors/boards/board_beats.hpp"

#include <string>
#include <utility>

namespace rover_can_bus::supervisor
{

void BoardBeats::take(const std::string & board, const BoardBeat & beat)
{
  beats_[board] = beat;
}

void BoardBeats::clear()
{
  beats_.clear();
}

HealthReading BoardBeats::apply(HealthReading reading) const
{
  for (BoardReading & board : reading.boards) {
    const auto found = beats_.find(board.name);
    if (found == beats_.end()) {
      continue;
    }
    board.heartbeat_delay = found->second.delay;
    if (board.state == "healthy" && !found->second.ready) {
      board.state = "unhealthy";
      board.reason = found->second.reason;
    }
  }
  return reading;
}

}  // namespace rover_can_bus::supervisor
