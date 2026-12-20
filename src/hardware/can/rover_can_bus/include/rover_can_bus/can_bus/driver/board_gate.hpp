// Which boards may be sent to and heard: the gate of each board. No ROS.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <vector>

#include "rover_can_bus/can_bus/driver/board_restarts.hpp"
#include "rover_can_bus/can_bus/driver/driver_events.hpp"
#include "rover_can_bus/can_bus/driver/tx_feed.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

// One gate per board: odd while the board is stopped, and different after every change, so that a
// frame being retried can tell. Written with the feed mutex held, read without a lock.
//
// Example (inside Driver):
//   BoardGate gate(feed, restarts, 5, events);
//   gate.set(1, false);                     // stop board 1: its safe frames go out once
//   const bool open = !BoardGate::closed(gate.gate(frame.id));
class BoardGate
{
public:
  BoardGate(TxFeed & feed, BoardRestarts & restarts, int id_shift, const DriverEvents & events)
  : feed_(feed), restarts_(restarts), events_(events), id_shift_(id_shift) {}

  uint16_t board_of(uint16_t id) const
  {
    return static_cast<uint16_t>((id & kMaxId) >> id_shift_);
  }

  uint32_t gate(uint16_t id) const {return gates_[board_of(id)].load(std::memory_order_relaxed);}

  static bool closed(uint32_t gate) {return (gate & 1U) != 0;}

  // The watchdog's safe frames of the boards that run.
  std::vector<Frame> open_safe() const;

  // Stops (false) or starts (true) one board. Doing it twice changes nothing.
  void set(uint8_t node, bool enable);
  bool enabled(uint8_t node) const {return !closed(gates_[node].load(std::memory_order_relaxed));}

private:
  // With the feed mutex held, the board's gate just closed: what waits for it goes, its safe frames
  // (and stops given up on a busy bus) are queued as stops that pass the gate.
  void say_goodbye(uint8_t node);

  TxFeed & feed_;
  BoardRestarts & restarts_;
  const DriverEvents & events_;
  const int id_shift_;
  alignas(64) std::array<std::atomic<uint32_t>, kMaxId + 1> gates_{};  // away from the counters
};

}  // namespace rover_can_bus
