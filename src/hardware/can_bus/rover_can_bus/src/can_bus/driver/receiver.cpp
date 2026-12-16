#include "rover_can_bus/can_bus/driver/receiver.hpp"

#include <algorithm>
#include <chrono>
#include <mutex>
#include <vector>

#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"
#include "rover_can_bus/can_bus/threads/realtime_priority.hpp"

namespace rover_can_bus
{
namespace
{

using Clock = std::chrono::steady_clock;
using std::chrono::duration_cast;
using std::chrono::nanoseconds;

uint64_t since(Clock::time_point from)
{
  return static_cast<uint64_t>(
    std::max<int64_t>(0, duration_cast<nanoseconds>(Clock::now() - from).count()));
}

}  // namespace

// Frames that waited when the thread came back to read: those it took, and more if the socket
// is still not empty (only asked when the batch was full, so it costs nothing otherwise).
void Receiver::record_batch(const Bus & bus, std::size_t size, std::size_t most)
{
  batch_sizes_.record(size);
  uint64_t waiting = size;
  if (size >= most) {
    ++batch_full_;
    if (bus.more_waiting()) {
      ++waiting;
    }
  }
  if (waiting > backlog_max_.load(std::memory_order_relaxed)) {
    backlog_max_ = waiting;
  }
}

void Receiver::run()
{
  if (options_.rx_priority > 0 && !set_realtime_priority(options_.rx_priority)) {
    placement_.rx_priority_refused = true;  // logged by the send thread
  }
  if (!options_.rx_cpus.empty()) {
    if (set_thread_affinity(options_.rx_cpus)) {
      std::lock_guard<std::mutex> lock(placement_.mutex);
      placement_.rx_pinned = options_.rx_cpus;
    } else {
      placement_.rx_pin_refused = true;  // logged by the send thread
    }
  }
  const std::size_t batch_size = std::max<std::size_t>(options_.rx_batch, 1);
  std::vector<Frame> batch;
  batch.reserve(batch_size);
  Clock::time_point left;  // end of the last receive()
  bool have_left = false;
  while (running_) {
    std::shared_ptr<Link> from = link_.usable_or_wait();
    if (!from) {
      have_left = false;
      continue;
    }
    batch.clear();
    const bool timing = live_.rx_timing;
    if (timing && have_left) {
      gap_ns_.record(since(left));
    }
    const int wait_ms = static_cast<int>(live_.receive_wait_ns / 1000000);
    if (!from->bus->receive(batch, batch_size, wait_ms)) {
      from->lost = true;
    }
    if (timing) {
      left = Clock::now();
      have_left = true;
      if (!batch.empty()) {
        record_batch(*from->bus, batch.size(), batch_size);
      }
    }
    for (const Frame & frame : batch) {
      ++counters_.received;
      ++counters_.boards.of(gate_.board_of(frame.id)).rx_frames;
      if (BoardGate::closed(gate_.gate(frame.id))) {
        ++counters_.ignored_stopped;
        continue;
      }
      restarts_.heard(gate_.board_of(frame.id));
      const auto begun = timing ? Clock::now() : Clock::time_point{};
      try {
        on_frame_(frame);
      } catch (...) {  // one bad frame must not end reception
        ++counters_.callback_errors;
      }
      if (timing) {
        on_frame_ns_.record(since(begun));
      }
    }
  }
}

void Receiver::fill(RxTiming & timing) const
{
  const auto us = [](uint64_t ns) {return static_cast<double>(ns) / 1000.0;};
  timing.on_frame_us_p50 = us(on_frame_ns_.percentile(0.5));
  timing.on_frame_us_p99 = us(on_frame_ns_.percentile(0.99));
  timing.on_frame_us_p999 = us(on_frame_ns_.percentile(0.999));
  timing.on_frame_us_max = us(on_frame_ns_.max());
  timing.gap_us_p99 = us(gap_ns_.percentile(0.99));
  timing.gap_us_max = us(gap_ns_.max());
  timing.backlog_max = backlog_max_;
  timing.batches = batch_sizes_.count();
  timing.batch_full = batch_full_;
  timing.batch_p50 = batch_sizes_.percentile(0.5);
  timing.batch_p99 = batch_sizes_.percentile(0.99);
}

}  // namespace rover_can_bus
