// What a Driver is given: its options and the three callbacks. No ROS.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rover_can/frame/bus.hpp"

namespace rover_can
{

// Opens the bus. nullptr when it cannot be opened, why says what failed.
using OpenBus = std::function<std::unique_ptr<Bus>(std::string & why)>;
// Called from the receive thread for every frame, so it must be quick.
using FrameHandler = std::function<void(const Frame &)>;
// Warnings, called from any thread.
using WarnHandler = std::function<void(const std::string &)>;

// The values of one Driver, in nanoseconds and counts.
//
// Example:
//   DriverOptions options;
//   options.command_timeout_ns = 200000000;
//   options.id_shift = 5;
struct DriverOptions
{
  int64_t command_timeout_ns = 200000000;
  int64_t reconnect_ns = 500000000;
  std::size_t event_queue = 256;
  std::size_t rx_batch = 64;
  bool rx_timing = true;  // time the receive thread (steady_clock reads only), see DriverStats::rx
  int rx_priority = 0;  // SCHED_FIFO priority, 0: normal. Without permission a warning, no failure
  int tx_priority = 0;
  std::vector<int> rx_cpus;  // the thread pins itself to these at start, empty: not pinned
  std::vector<int> tx_cpus;
  int id_shift = 5;  // a stop drops what waits for its board: node = id >> id_shift
  // A board heard again after this long a silence has restarted: what waits for it is dropped.
  // 0: off
  int64_t board_silent_ns = 0;
  // sending the key id makes the watchdog forget these ids, e.g. a change of control mode
  std::map<uint16_t, std::vector<uint16_t>> cancels;
};

}  // namespace rover_can
