// The receive thread of a Driver: reads the bus in batches and hands each frame on. No ROS.
#pragma once

#include <atomic>
#include <utility>

#include "rover_can_bus/can_bus/driver/board_gate.hpp"
#include "rover_can_bus/can_bus/driver/board_restarts.hpp"
#include "rover_can_bus/can_bus/driver/bus_link.hpp"
#include "rover_can_bus/can_bus/driver/driver_options.hpp"
#include "rover_can_bus/can_bus/driver/driver_stats.hpp"
#include "rover_can_bus/can_bus/driver/live_timings.hpp"
#include "rover_can_bus/can_bus/threads/histogram.hpp"

namespace rover_can_bus
{

// The loop of the receive thread. It only reads and hands each frame of an open gate to on_frame,
// so on_frame must be quick. With rx_timing it measures its batches and the time in on_frame.
//
// Example (inside Driver):
//   Receiver receiver(options, live, link, gate, restarts, counters, placement, on_frame, running);
//   std::thread rx([&receiver] {receiver.run();});  // returns when running turns false
class Receiver
{
public:
  Receiver(
    const DriverOptions & options, const LiveTimings & live, BusLink & link, BoardGate & gate,
    BoardRestarts & restarts, DriverCounters & counters, ThreadPlacement & placement,
    FrameHandler on_frame, const std::atomic<bool> & running)
  : options_(options), live_(live), link_(link), gate_(gate), restarts_(restarts),
    counters_(counters),
    placement_(placement), on_frame_(std::move(on_frame)), running_(running) {}

  void run();

  // The measurements, all zero when rx_timing is off.
  void fill(RxTiming & timing) const;

private:
  void record_batch(const Bus & bus, std::size_t size, std::size_t most);

  const DriverOptions & options_;
  const LiveTimings & live_;  // read at every use, so a change applies at once
  BusLink & link_;
  BoardGate & gate_;
  BoardRestarts & restarts_;
  DriverCounters & counters_;
  ThreadPlacement & placement_;
  const FrameHandler on_frame_;
  const std::atomic<bool> & running_;

  // Written by the receive thread only, read by fill().
  Log2Histogram on_frame_ns_;
  Log2Histogram gap_ns_;
  Log2Histogram batch_sizes_;
  std::atomic<uint64_t> backlog_max_{0};
  std::atomic<uint64_t> batch_full_{0};
};

}  // namespace rover_can_bus
