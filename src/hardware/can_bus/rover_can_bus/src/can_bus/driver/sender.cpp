#include "rover_can_bus/can_bus/driver/sender.hpp"

#include <algorithm>
#include <chrono>
#include <mutex>
#include <thread>

#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"
#include "rover_can_bus/can_bus/threads/realtime_priority.hpp"
#include "rover_can_bus/can_bus/threads/steady_time.hpp"

namespace rover_can_bus
{
namespace
{

using std::chrono::nanoseconds;

// Nanoseconds from a steady clock stamp to now, 0 for a frame that has none.
uint64_t since_ns(int64_t stamp_ns)
{
  return stamp_ns > 0 ? static_cast<uint64_t>(std::max<int64_t>(0, steady_ns() - stamp_ns)) : 0;
}

}  // namespace

void Sender::begin()
{
  link_.forget_error();
  next_report_ = Clock::time_point();
  next_open_ = Clock::now() + nanoseconds(live_.reconnect_ns.load());
}

void Sender::reconnect()
{
  auto opened = link_.open();
  if (!opened) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(feed_.mutex);
    // The boards may have heard nothing for a while: start safe, and forget the commands older
    // than command_timeout. The newest younger one of each id goes out after the safe frames.
    merge(feed_.pending_safe, gate_.open_safe());
    feed_.watchdog.reset();
    feed_.watchdog.due(steady_ns());  // starts the timers, the frames are already pending
    for (const uint16_t id :
      feed_.queue->keep_commands_since(steady_ns() - live_.command_timeout_ns))
    {
      feed_.drop_pending(id);  // as in send(): the newer command replaces the safe frame
      feed_.watchdog.fed(id, steady_ns());
    }
    restarts_.forget_all();
  }
  next_safe_ = Clock::time_point();
  ++counters_.reconnects;
  link_.set(std::move(opened));
  warn_("bus reopened");
  events_.post(EventSource::kLink, -1, "bus reopened");
}

// Sends one frame, waiting out a full transmit queue. False when it was given up. A droppable
// frame (command or event) is discarded when a stop for its board passes it. A frame for a board
// that is stopped, or was meanwhile, is discarded too unless it passes the gate.
bool Sender::transmit(Link & to, const Frame & frame, bool droppable, bool let_stops_pass)
{
  const auto give_up = Clock::now() + nanoseconds(live_.retry_for_ns.load());
  const uint32_t at_entry = gate_.gate(frame.id);
  while (!to.lost) {
    Frame stop;
    if (let_stops_pass && feed_.queue->has_stop() && feed_.queue->pop(stop, nanoseconds(0))) {
      const bool stopped = transmit_stop(to, stop, false);
      if (droppable && stop.id >> options_.id_shift == frame.id >> options_.id_shift) {
        return true;
      }
      if (stop.id == frame.id) {
        return stopped;  // the stop replaces it
      }
      continue;
    }
    if (!frame.passes_gate &&
      (BoardGate::closed(at_entry) || gate_.gate(frame.id) != at_entry))
    {
      return true;
    }
    const SendResult result = to.bus->send(frame);
    if (result == SendResult::kSent) {
      ++counters_.sent;
      ++counters_.boards.of(gate_.board_of(frame.id)).sent;
      if (frame.arrived_ns > 0) {
        latency_ns_.record(since_ns(frame.arrived_ns));
      }
      return true;
    }
    if (result == SendResult::kLost) {
      to.lost = true;
    } else if (Clock::now() >= give_up) {
      break;
    } else {
      std::this_thread::sleep_for(nanoseconds(live_.retry_pause_ns.load()));
    }
  }
  ++counters_.send_failed;
  return false;
}

// A stop is never thrown away: a lost bus keeps it for the next one, a bus that stays busy leaves
// it with the safe frames, which are tried again until sent.
bool Sender::transmit_stop(Link & to, const Frame & stop, bool let_stops_pass)
{
  const bool done = transmit(to, stop, false, let_stops_pass);
  if (!done && to.lost) {
    feed_.queue->requeue_stop(stop);
  } else if (!done) {
    std::lock_guard<std::mutex> lock(feed_.mutex);
    merge(feed_.pending_safe, {stop});
  }
  return done;
}

bool Sender::transmit_queued(Link & to, const Frame & frame, Kind kind)
{
  return kind == Kind::kStop ? transmit_stop(to, frame) : transmit(to, frame, true);
}

// One try for each pending safe frame. What is given up stays for a later try. Not held while
// sending, so send() may remove frames meanwhile.
void Sender::send_pending(Link & to)
{
  if (Clock::now() < next_safe_) {
    return;
  }
  std::size_t i = 0;
  while (!to.lost) {
    Frame safe;
    {
      std::lock_guard<std::mutex> lock(feed_.mutex);
      if (i >= feed_.pending_safe.size()) {
        break;
      }
      safe = feed_.pending_safe[i];
    }
    const bool done = transmit(to, safe, false);
    std::lock_guard<std::mutex> lock(feed_.mutex);
    if (done) {
      feed_.drop_pending(safe.id);
    } else if (i < feed_.pending_safe.size() && feed_.pending_safe[i].id == safe.id) {
      ++i;
    }
  }
  // after a lost bus reconnect() resets this, so the next bus gets them at once
  next_safe_ =
    i > 0 ? Clock::now() + nanoseconds(live_.safe_retry_every_ns.load()) : Clock::time_point();
}

// Warnings for what the other threads only count.
void Sender::report(bool now)
{
  if (!now && Clock::now() < next_report_) {
    return;
  }
  bool said = false;
  const auto say = [this, &said](uint64_t total, uint64_t & before, const char * what) {
      if (total != before) {
        warn_(std::to_string(total - before) + what);
        before = total;
        said = true;
      }
    };
  say(counters_.send_failed, reported_failed_, " frames could not be sent");
  say(counters_.events_refused, reported_refused_, " frames refused, event queue full or bus lost");
  say(counters_.callback_errors, reported_errors_, " received frames raised an exception");
  if (placement_.rx_priority_refused.exchange(false)) {
    warn_("no permission for SCHED_FIFO, receive thread runs at normal priority");
  }
  if (placement_.rx_pin_refused.exchange(false)) {
    warn_(
      "receive thread could not be pinned to cpus " + cpu_list_text(options_.rx_cpus) +
      ", runs unpinned");
  }
  if (said) {
    next_report_ = Clock::now() + nanoseconds(live_.report_every_ns.load());
  }
}

void Sender::run()
{
  if (options_.tx_priority > 0 && !set_realtime_priority(options_.tx_priority)) {
    warn_("no permission for SCHED_FIFO, send thread runs at normal priority");
  }
  if (!options_.tx_cpus.empty()) {
    if (set_thread_affinity(options_.tx_cpus)) {
      std::lock_guard<std::mutex> lock(placement_.mutex);
      placement_.tx_pinned = options_.tx_cpus;
    } else {
      warn_(
        "send thread could not be pinned to cpus " + cpu_list_text(options_.tx_cpus) +
        ", runs unpinned");
    }
  }
  while (running_) {
    // Often enough that a silent command is noticed well within its timeout.
    const int64_t tick_min = live_.send_tick_min_ns;
    const int64_t tick_max = std::max<int64_t>(tick_min, live_.send_tick_max_ns);
    const nanoseconds tick(std::clamp<int64_t>(live_.command_timeout_ns / 10, tick_min, tick_max));
    report(false);
    auto to = link_.current();
    if (to && to->lost) {
      warn_("bus lost");
      events_.post(EventSource::kLink, -1, "bus lost");
      std::size_t dropped = 0;
      {
        std::lock_guard<std::mutex> lock(feed_.mutex);  // no event slips in behind the clearing
        link_.set(nullptr);
        dropped = feed_.queue->clear_events();  // one-off, must not be replayed later
      }
      if (dropped > 0) {
        warn_(std::to_string(dropped) + " waiting events dropped, bus lost");
      }
      to.reset();
      next_open_ = Clock::now() + nanoseconds(live_.reconnect_ns.load());
    }
    if (!to) {
      if (Clock::now() >= next_open_) {
        next_open_ = Clock::now() + nanoseconds(live_.reconnect_ns.load());
        reconnect();
      } else {
        link_.wait(tick, running_);
      }
      continue;
    }

    send_pending(*to);
    if (to->lost) {
      continue;
    }

    {
      std::lock_guard<std::mutex> lock(feed_.mutex);
      for (const Frame & safe : feed_.watchdog.due(steady_ns())) {
        if (!BoardGate::closed(gate_.gate(safe.id))) {
          feed_.queue->push_safe(safe);
          const uint16_t board = gate_.board_of(safe.id);
          ++counters_.boards.of(board).safe_frames;
          events_.post(EventSource::kWatchdog, board, "command silent, safe frame queued");
        }
      }
    }
    Frame frame;
    Kind kind;
    if (feed_.queue->pop(frame, tick, &kind)) {
      if (frame.queued_ns > 0) {
        queue_wait_ns_.record(since_ns(frame.queued_ns));
      }
      transmit_queued(*to, frame, kind);
    }
  }
  leave();
}

// Waiting stops, then every safe frame. Waiting events (e.g. a closed loop request) are dropped:
// nothing may start a board while the driver leaves.
void Sender::leave()
{
  feed_.queue->clear_events();
  auto to = link_.current();
  if (!to || to->lost) {
    to = link_.open();  // one more try, the boards should not be left running
    if (to) {
      link_.set(to);
    }
  }
  if (to) {
    feed_.queue->clear_commands();
    Frame frame;
    Kind kind;
    while (feed_.queue->pop(frame, nanoseconds(0), &kind)) {
      if (!transmit_queued(*to, frame, kind)) {
        break;  // a stuck bus: do not spend the time on a full queue
      }
    }
    merge(feed_.pending_safe, gate_.open_safe());
    for (const Frame & safe : feed_.pending_safe) {
      transmit(*to, safe, false);
    }
  }
  if (!to || to->lost) {
    warn_("bus lost while stopping, safe frames may not have been sent");
  }
  report(true);
}

void Sender::fill(TxTiming & timing) const
{
  const auto us = [](uint64_t ns) {return static_cast<double>(ns) / 1000.0;};
  timing.latency_us_p50 = us(latency_ns_.percentile(0.5));
  timing.latency_us_p99 = us(latency_ns_.percentile(0.99));
  timing.latency_us_max = us(latency_ns_.max());
  timing.queue_wait_us_p99 = us(queue_wait_ns_.percentile(0.99));
}

}  // namespace rover_can_bus
