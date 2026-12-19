// What a Driver counts and measures, and the counters its threads share.
#pragma once

#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <vector>

#include "rover_can_bus/can_bus/driver/board_counters.hpp"

namespace rover_can_bus
{

// What the receive thread measured (all zero when rx_timing is off). Times in microseconds. The
// percentiles are the top of a power-of-two bucket of nanoseconds: at most twice too high.
struct RxTiming
{
  double on_frame_us_p50 = 0;
  double on_frame_us_p99 = 0;
  double on_frame_us_p999 = 0;
  double on_frame_us_max = 0;   // time in on_frame per frame
  double gap_us_p99 = 0;
  double gap_us_max = 0;        // from the end of one receive() to the start of the next
  uint64_t backlog_max = 0;     // most frames waiting when the thread came back to read
  uint64_t batches = 0;         // receive() calls that returned frames
  uint64_t batch_full = 0;      // of those, how many hit rx_batch
  uint64_t batch_p50 = 0;
  uint64_t batch_p99 = 0;
};

// What the send thread measured, always on. Times in microseconds, with the same bucket rounding as
// RxTiming.
struct TxTiming
{
  double latency_us_p50 = 0;    // from a tx message arriving at the node to the frame on the socket
  double latency_us_p99 = 0;
  double latency_us_max = 0;
  double queue_wait_us_p99 = 0;  // from the queue taking a frame in to the send thread taking it
};

// A copy of the counts of a Driver, from Driver::stats().
//
// Example:
//   const DriverStats stats = driver.stats();
//   if (!stats.connected || stats.send_failed > 0) {warn("bus trouble");}
struct DriverStats
{
  uint64_t received = 0;
  uint64_t sent = 0;
  uint64_t send_failed = 0;    // given up after retries
  uint64_t events_refused = 0;  // event queue full or bus lost
  uint64_t replaced = 0;       // commands a newer one of the same board and type took the place of
  uint64_t reconnects = 0;
  uint64_t kernel_dropped = 0;
  uint64_t error_frames = 0;
  uint64_t callback_errors = 0;  // exceptions out of on_frame
  uint64_t refused_stopped = 0;  // send() for a stopped board
  uint64_t ignored_stopped = 0;  // received from a stopped board, not handed to on_frame
  RxTiming rx;
  TxTiming tx;
  std::map<uint8_t, BoardStats> boards;  // by node id, the boards with a count above zero
  std::vector<int> rx_cpus;  // where the threads are pinned, empty: not pinned or refused
  std::vector<int> tx_cpus;
  bool connected = false;
  bool bus_off = false;
};

// The counts that both threads and send() add to. Relaxed atomics, read by Driver::stats().
struct DriverCounters
{
  std::atomic<uint64_t> received{0};
  std::atomic<uint64_t> sent{0};
  std::atomic<uint64_t> send_failed{0};
  std::atomic<uint64_t> events_refused{0};
  std::atomic<uint64_t> reconnects{0};
  std::atomic<uint64_t> callback_errors{0};
  std::atomic<uint64_t> refused_stopped{0};
  std::atomic<uint64_t> ignored_stopped{0};
  BoardCounterTable boards;
};

// What the threads managed to pin and set at their start. The receive thread cannot log, so it
// leaves its refusals here and the send thread says them.
struct ThreadPlacement
{
  std::atomic<bool> rx_priority_refused{false};
  std::atomic<bool> rx_pin_refused{false};
  mutable std::mutex mutex;
  std::vector<int> rx_pinned;  // what the threads managed to pin themselves to
  std::vector<int> tx_pinned;
};

}  // namespace rover_can_bus
