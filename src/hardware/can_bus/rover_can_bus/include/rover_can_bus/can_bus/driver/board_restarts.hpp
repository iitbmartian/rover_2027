// Notices that a board has restarted: it was silent for a while and is heard again. No ROS.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include "rover_can_bus/can_bus/driver/driver_events.hpp"
#include "rover_can_bus/can_bus/driver/tx_feed.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

// When each board's newest frame arrived. A board heard again after silent_ns has restarted: what
// waits for it was meant for the board before, so it is dropped and only newer commands go out.
//
// Example (inside Driver):
//   BoardRestarts restarts(feed, 500000000, events);
//   restarts.heard(1);  // receive thread, at every frame of board 1
class BoardRestarts
{
public:
  // silent_ns 0: off.
  BoardRestarts(TxFeed & feed, int64_t silent_ns, const DriverEvents & events)
  : feed_(feed), events_(events), silent_ns_(silent_ns) {}

  // Takes effect at the next frame. From any thread.
  void set_silent(int64_t silent_ns) {silent_ns_ = silent_ns;}

  // A frame of this board just arrived. The receive thread writes it, others only forget.
  void heard(uint16_t board);

  // The board's silence is no restart: it was stopped, or the bus was silent.
  void forget(uint8_t board) {heard_ns_[board].store(0, std::memory_order_relaxed);}
  void forget_all();

private:
  TxFeed & feed_;
  const DriverEvents & events_;
  std::atomic<int64_t> silent_ns_;
  // Steady clock, ns, 0: none yet. Away from the other atomics.
  alignas(64) std::array<std::atomic<int64_t>, kMaxId + 1> heard_ns_{};
};

}  // namespace rover_can_bus
