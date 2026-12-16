// What a Driver is given: its options and the three callbacks. No ROS.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rover_can_bus/frame/bus.hpp"

namespace rover_can_bus
{

// Opens the bus. nullptr when it cannot be opened, why says what failed.
using OpenBus = std::function<std::unique_ptr<Bus>(std::string & why)>;
// Called from the receive thread for every frame, so it must be quick.
using FrameHandler = std::function<void(const Frame &)>;
// Warnings, called from any thread.
using WarnHandler = std::function<void(const std::string &)>;

// The values of one Driver, in nanoseconds and counts. CanBusNode sets every member from its
// parameters (configs/can/driver.yaml); members start at zero.
//
// Example:
//   DriverOptions options;
//   options.command_timeout_ns = 200000000;
//   options.id_shift = 5;
struct DriverOptions
{
  int64_t command_timeout_ns{};
  int64_t reconnect_ns{};
  std::size_t event_queue{};
  std::size_t rx_batch{};
  bool rx_timing{};  // time the receive thread (steady_clock reads only), see DriverStats::rx
  int rx_priority{};  // SCHED_FIFO priority, 0: normal. Without permission a warning, no failure
  int tx_priority{};
  std::vector<int> rx_cpus;  // the thread pins itself to these at start, empty: not pinned
  std::vector<int> tx_cpus;
  int id_shift{};  // a stop drops what waits for its board: node = id >> id_shift
  // A board heard again after this long a silence has restarted: what waits for it is dropped.
  // 0: off
  int64_t board_silent_ns{};
  int64_t retry_pause_ns{};       // wait before sending again into a full kernel queue
  int64_t retry_for_ns{};         // how long one frame is retried before it is given up
  int64_t report_every_ns{};      // warnings about counted failures come at most this often
  int64_t safe_retry_every_ns{};  // a safe frame that was not sent is tried again after this
  int64_t receive_wait_ns{};      // how long one read of the bus waits, so stop() is noticed
  int64_t link_wait_ns{};         // how long the receive thread waits for a bus to be reopened
  int64_t send_tick_min_ns{};     // shortest wait of the send thread between two looks
  int64_t send_tick_max_ns{};     // longest wait of the send thread between two looks
  // sending the key id makes the watchdog forget these ids, e.g. a change of control mode
  std::map<uint16_t, std::vector<uint16_t>> cancels;
};

}  // namespace rover_can_bus
