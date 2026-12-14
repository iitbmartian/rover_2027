// The values of a Driver that a change takes up while its threads run.
#pragma once

#include <atomic>
#include <cstdint>

#include "rover_can_bus/can_bus/driver/driver_options.hpp"

namespace rover_can_bus
{

// Each value is one atomic that the threads read when they need it and set() writes. The other
// members of DriverOptions are read once, when the driver starts.
//
// Example (inside Driver):
//   LiveTimings live(options);
//   live.set(newer_options);                     // from any thread
//   const int64_t wait = live.receive_wait_ns;   // in a thread's loop
struct LiveTimings
{
  explicit LiveTimings(const DriverOptions & options) {set(options);}

  void set(const DriverOptions & options);

  std::atomic<int64_t> command_timeout_ns{0};
  std::atomic<int64_t> reconnect_ns{0};
  std::atomic<bool> rx_timing{false};
  std::atomic<int64_t> board_silent_ns{0};
  std::atomic<int64_t> retry_pause_ns{0};
  std::atomic<int64_t> retry_for_ns{0};
  std::atomic<int64_t> report_every_ns{0};
  std::atomic<int64_t> safe_retry_every_ns{0};
  std::atomic<int64_t> receive_wait_ns{0};
  std::atomic<int64_t> link_wait_ns{0};
  std::atomic<int64_t> send_tick_min_ns{0};
  std::atomic<int64_t> send_tick_max_ns{0};
};

}  // namespace rover_can_bus
