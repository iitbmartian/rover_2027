#include "rover_can/can_bus/driver/board_restarts.hpp"

#include "rover_can/can_bus/threads/steady_time.hpp"

namespace rover_can
{

void BoardRestarts::heard(uint16_t board)
{
  const int64_t now = steady_ns();
  const int64_t before = heard_ns_[board].exchange(now, std::memory_order_relaxed);
  if (silent_ns_ > 0 && before != 0 && now - before > silent_ns_) {
    std::lock_guard<std::mutex> lock(feed_.mutex);
    feed_.queue->drop_board(board);
  }
}

void BoardRestarts::forget_all()
{
  for (auto & heard : heard_ns_) {
    // the bus was silent, the boards did not restart
    heard.store(0, std::memory_order_relaxed);
  }
}

}  // namespace rover_can
