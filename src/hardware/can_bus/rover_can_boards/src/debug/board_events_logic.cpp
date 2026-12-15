#include "rover_can_boards/debug/board_events.hpp"

#include <string>

namespace rover_can_boards
{

void BoardEvents::heartbeat(bool ready, const std::string & reason, int64_t now_ns)
{
  if (heartbeat_told_ && ready == ready_ && reason == reason_) {
    return;
  }
  heartbeat_told_ = true;
  ready_ = ready;
  reason_ = reason;
  log_.add(ready ? "heartbeat ready" : "heartbeat not ready: " + reason, now_ns);
}

void BoardEvents::brake(bool engaged, int64_t now_ns)
{
  if (engaged == brake_) {
    return;
  }
  brake_ = engaged;
  log_.add(engaged ? "brake engaged" : "brake released", now_ns);
}

void BoardEvents::refusal(const std::string & side, const std::string & why, int64_t now_ns)
{
  log_.add(side + " refused: " + why, now_ns);
}

}  // namespace rover_can_boards
