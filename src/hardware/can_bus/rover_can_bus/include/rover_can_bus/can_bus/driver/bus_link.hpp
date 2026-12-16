// The opened bus of a Driver: opening it, swapping it for the next one, and who is waiting for it.
// No ROS.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "rover_can_bus/can_bus/driver/driver_options.hpp"
#include "rover_can_bus/can_bus/driver/driver_stats.hpp"
#include "rover_can_bus/frame/bus.hpp"

namespace rover_can_bus
{

// One opened bus. Shared, so the receive thread keeps it alive while the send thread replaces it.
struct Link
{
  explicit Link(std::unique_ptr<Bus> opened)
  : bus(std::move(opened)) {}
  std::unique_ptr<Bus> bus;
  std::atomic<bool> lost{false};
};

// The current Link of a Driver. The mutex is never held while sending, receiving, opening or
// logging.
//
// Example (inside Driver):
//   BusLink link(factory, warn, reopen_wait);
//   link.set(link.open());
//   std::shared_ptr<Link> now = link.current();
class BusLink
{
public:
  // reopen_wait: how long the receive thread waits for a change while there is no usable bus.
  BusLink(OpenBus factory, WarnHandler warn, std::chrono::nanoseconds reopen_wait);

  // Opens a bus, nullptr when it cannot be opened. A reason is warned once, not at every attempt.
  // Send thread, and start() before it runs.
  std::shared_ptr<Link> open();
  void forget_error() {open_error_.clear();}  // the next failure is warned again

  std::shared_ptr<Link> current() const;
  // Replaces the link, adding the counts of the old bus to the totals of closed ones.
  void set(std::shared_ptr<Link> next);
  bool connected() const;

  // The receive thread: the link when it is usable, else nullptr after waiting a little for a
  // change.
  std::shared_ptr<Link> usable_or_wait();
  // The send thread without a bus: waits for a change or until running ends.
  void wait(std::chrono::nanoseconds tick, const std::atomic<bool> & running);
  void wake() {changed_.notify_all();}
  // The wait of usable_or_wait(), from the next wait on. From any thread.
  void set_reopen_wait(std::chrono::nanoseconds wait) {reopen_wait_ = wait.count();}

  // Adds the bus counts (kernel drops, error frames) and the state of the link to the stats.
  void fill(DriverStats & stats) const;

private:
  const OpenBus factory_;
  const WarnHandler warn_;
  std::atomic<int64_t> reopen_wait_;  // ns
  std::string open_error_;
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  std::shared_ptr<Link> link_;
  uint64_t old_dropped_ = 0;  // counts of buses already closed
  uint64_t old_error_frames_ = 0;
};

}  // namespace rover_can_bus
