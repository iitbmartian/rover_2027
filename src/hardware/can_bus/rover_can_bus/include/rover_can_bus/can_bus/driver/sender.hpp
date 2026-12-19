// The send thread of a Driver: the queue, the safe frames, the retries and the reconnects. No ROS.
#pragma once

#include <atomic>
#include <chrono>
#include <string>
#include <utility>

#include "rover_can_bus/can_bus/driver/board_gate.hpp"
#include "rover_can_bus/can_bus/driver/board_restarts.hpp"
#include "rover_can_bus/can_bus/driver/bus_link.hpp"
#include "rover_can_bus/can_bus/driver/driver_events.hpp"
#include "rover_can_bus/can_bus/driver/driver_options.hpp"
#include "rover_can_bus/can_bus/driver/driver_stats.hpp"
#include "rover_can_bus/can_bus/driver/live_timings.hpp"
#include "rover_can_bus/can_bus/driver/tx_feed.hpp"
#include "rover_can_bus/can_bus/threads/histogram.hpp"

namespace rover_can_bus
{

// The loop of the send thread. It takes frames in the order of the TxQueue, adds the safe frames of
// silent commands, reopens a lost bus every reconnect period (safe frames first, then the newest
// command of each id that is younger than command_timeout) and warns about what the other threads
// only count. It measures how long a frame took from the tx message to the socket and how long it
// waited in the queue. When running ends it sends the waiting stops and every safe frame.
//
// Example (inside Driver):
//   Sender sender(
//     options, live, link, feed, gate, restarts, counters, placement, warn, events, running);
//   sender.begin();
//   std::thread tx([&sender] {sender.run();});
class Sender
{
public:
  Sender(
    const DriverOptions & options, const LiveTimings & live, BusLink & link, TxFeed & feed,
    BoardGate & gate, BoardRestarts & restarts, DriverCounters & counters,
    ThreadPlacement & placement, WarnHandler warn, const DriverEvents & events,
    const std::atomic<bool> & running)
  : options_(options), live_(live), link_(link), feed_(feed), gate_(gate), restarts_(restarts),
    counters_(counters), placement_(placement), warn_(std::move(warn)), events_(events),
    running_(running) {}

  // Before the threads start: the timers of a fresh run.
  void begin();
  // With the feed mutex held, before the threads start: the safe frames are tried at once.
  void reset_safe_timer() {next_safe_ = Clock::time_point();}

  void run();

  // The measurements of the frames sent so far.
  void fill(TxTiming & timing) const;

private:
  using Clock = std::chrono::steady_clock;

  void reconnect();
  bool transmit(Link & to, const Frame & frame, bool droppable, bool let_stops_pass = true);
  bool transmit_stop(Link & to, const Frame & stop, bool let_stops_pass = true);
  bool transmit_queued(Link & to, const Frame & frame, Kind kind);
  void send_pending(Link & to);
  void report(bool now);
  void leave();

  const DriverOptions & options_;
  const LiveTimings & live_;  // read at every use, so a change applies at once
  BusLink & link_;
  TxFeed & feed_;
  BoardGate & gate_;
  BoardRestarts & restarts_;
  DriverCounters & counters_;
  ThreadPlacement & placement_;
  const WarnHandler warn_;
  const DriverEvents & events_;
  const std::atomic<bool> & running_;

  // Written by the send thread only, read by fill().
  Log2Histogram latency_ns_;
  Log2Histogram queue_wait_ns_;

  // Only the send thread (and begin() before it runs) touches these.
  Clock::time_point next_safe_;
  Clock::time_point next_open_;
  Clock::time_point next_report_;
  uint64_t reported_failed_ = 0;
  uint64_t reported_refused_ = 0;
  uint64_t reported_errors_ = 0;
};

}  // namespace rover_can_bus
