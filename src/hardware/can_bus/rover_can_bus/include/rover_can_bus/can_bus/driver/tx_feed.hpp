// What the callers of send() and the send thread share: the queue, the watchdog and the safe
// frames that wait. No ROS.
#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include "rover_can_bus/can_bus/queue/command_watchdog.hpp"
#include "rover_can_bus/can_bus/queue/tx_queue.hpp"
#include "rover_can_bus/frame/frame.hpp"

namespace rover_can_bus
{

// Adds frames, replacing those of the same id.
void merge(std::vector<Frame> & into, const std::vector<Frame> & from);

// Everything behind one mutex. The mutex keeps "a command arrived" and "a command is silent" from
// crossing, so a safe frame never replaces a newer command. It also guards pending_safe and queue
// while the driver runs.
//
// Example (inside Driver):
//   TxFeed feed(200000000, safe_rules);
//   std::lock_guard<std::mutex> lock(feed.mutex);
//   feed.drop_pending(id);
struct TxFeed
{
  TxFeed(int64_t timeout_ns, std::vector<SafeRule> rules)
  : watchdog(timeout_ns, std::move(rules)) {}

  // With mutex held.
  void drop_pending(uint16_t id);

  std::mutex mutex;
  std::unique_ptr<TxQueue> queue;
  CommandWatchdog watchdog;
  std::atomic<bool> running{false};
  std::vector<Frame> pending_safe;  // not sent yet
};

}  // namespace rover_can_bus
