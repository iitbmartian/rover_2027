// What the driver counts for each board, and a copy of it.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include "rover_can_bus/can_bus/topics/refusal_reason.hpp"

namespace rover_can_bus
{

// A copy of the counts of one board, from BoardCounters::snapshot().
struct BoardStats
{
  uint64_t rx_frames = 0;             // frames heard from the board
  uint64_t sent = 0;                  // frames written to the bus for it
  uint64_t replaced = 0;              // commands a newer one of the same type took the place of
  uint64_t refused_wrong_node = 0;    // tx topic frames whose node_id is not the board's
  uint64_t refused_not_in_class = 0;  // tx topic frames of a type the board's class lacks
  uint64_t refused_wrong_length = 0;  // tx topic frames of the wrong length
  uint64_t refused_stopped = 0;       // frames for the board while it was stopped
  uint64_t refused_queue_full = 0;    // events refused, queue full or bus lost
  uint64_t safe_frames = 0;           // safe frames the watchdog fired for a silent command
  uint64_t heartbeats = 0;            // heartbeats the driver took in for it

  uint64_t refused() const
  {
    return refused_wrong_node + refused_not_in_class + refused_wrong_length + refused_stopped +
           refused_queue_full;
  }
};

// The counts of one board. Any thread adds, any thread reads.
//
// Example:
//   BoardCounters counters;
//   counters.refuse(RefusalReason::kWrongLength);
//   ++counters.heartbeats;
//   const BoardStats stats = counters.snapshot();  // stats.refused_wrong_length == 1
struct BoardCounters
{
  // Counts one refusal of the tx topic check under its reason.
  void refuse(RefusalReason reason);

  BoardStats snapshot() const;

  std::atomic<uint64_t> rx_frames{0};
  std::atomic<uint64_t> sent{0};
  std::atomic<uint64_t> replaced{0};
  std::atomic<uint64_t> refused_wrong_node{0};
  std::atomic<uint64_t> refused_not_in_class{0};
  std::atomic<uint64_t> refused_wrong_length{0};
  std::atomic<uint64_t> refused_stopped{0};
  std::atomic<uint64_t> refused_queue_full{0};
  std::atomic<uint64_t> safe_frames{0};
  std::atomic<uint64_t> heartbeats{0};
};

// One BoardCounters for each node id a frame can carry.
//
// Example:
//   BoardCounterTable table;
//   ++table.of(1).sent;
//   const bool heard = table.of(1).snapshot().sent == 1;
class BoardCounterTable
{
public:
  static constexpr std::size_t kNodes = 256;

  BoardCounters & of(uint16_t node) {return counters_[node % kNodes];}
  const BoardCounters & of(uint16_t node) const {return counters_[node % kNodes];}

private:
  std::array<BoardCounters, kNodes> counters_;
};

}  // namespace rover_can_bus
