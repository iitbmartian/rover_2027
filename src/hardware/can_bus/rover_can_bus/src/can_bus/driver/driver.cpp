#include "rover_can_bus/can_bus/driver/driver.hpp"

#include <chrono>
#include <mutex>
#include <thread>
#include <utility>

#include "rover_can_bus/can_bus/driver/board_gate.hpp"
#include "rover_can_bus/can_bus/driver/board_restarts.hpp"
#include "rover_can_bus/can_bus/driver/bus_link.hpp"
#include "rover_can_bus/can_bus/driver/live_timings.hpp"
#include "rover_can_bus/can_bus/driver/receiver.hpp"
#include "rover_can_bus/can_bus/driver/sender.hpp"
#include "rover_can_bus/can_bus/driver/tx_feed.hpp"
#include "rover_can_bus/can_bus/threads/steady_time.hpp"

namespace rover_can_bus
{

// The parts of one Driver and the order they are built in: each part holds references to the ones
// above it.
struct Driver::Impl
{
  Impl(
    DriverOptions o, std::vector<SafeRule> rules, BusFactory factory, FrameCallback frame,
    LogCallback log, EventHandler on_event)
  : options(o), live(o), events(std::move(on_event)), feed(o.command_timeout_ns, std::move(rules)),
    link(std::move(factory), log, std::chrono::nanoseconds(o.link_wait_ns)),
    restarts(feed, o.board_silent_ns, events), gate(feed, restarts, o.id_shift, events),
    receiver(
      options, live, link, gate, restarts, counters, placement, std::move(frame),
      feed.running),
    sender(
      options, live, link, feed, gate, restarts, counters, placement, log, events,
      feed.running) {}

  const DriverOptions options;
  LiveTimings live;
  const DriverEvents events;
  DriverCounters counters;
  ThreadPlacement placement;
  TxFeed feed;
  BusLink link;
  BoardRestarts restarts;
  BoardGate gate;
  Receiver receiver;
  Sender sender;

  std::mutex lifecycle_mutex;  // start and stop
  std::thread rx_thread;
  std::thread tx_thread;
};

Driver::Driver(
  DriverOptions options, std::vector<SafeRule> safe_rules, BusFactory factory,
  FrameCallback on_frame, LogCallback warn, EventHandler on_event)
: impl_(std::make_unique<Impl>(
      options, std::move(safe_rules), std::move(factory), std::move(on_frame), std::move(warn),
      std::move(on_event))) {}

Driver::~Driver()
{
  stop();
}

void Driver::start()
{
  Impl & d = *impl_;
  std::lock_guard<std::mutex> lifecycle(d.lifecycle_mutex);
  if (d.feed.running) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(d.placement.mutex);
    d.placement.rx_pinned.clear();
    d.placement.tx_pinned.clear();
  }
  d.sender.begin();
  // Opened here, before any command can be accepted, so the safe frames are the first ones.
  d.link.set(d.link.open());
  {
    std::lock_guard<std::mutex> lock(d.feed.mutex);
    d.feed.queue = std::make_unique<TxQueue>(
      d.options.event_queue, d.options.id_shift, &d.counters.boards);
    d.sender.reset_safe_timer();
    d.feed.watchdog.reset();
    d.feed.pending_safe = d.link.current() ? d.gate.open_safe() : std::vector<Frame>();
    d.feed.watchdog.due(steady_ns());
    d.feed.running = true;
  }
  d.rx_thread = std::thread([&d] {d.receiver.run();});
  d.tx_thread = std::thread([&d] {d.sender.run();});
}

void Driver::stop()
{
  Impl & d = *impl_;
  std::lock_guard<std::mutex> lifecycle(d.lifecycle_mutex);
  if (!d.feed.running) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(d.feed.mutex);  // no send() is accepted after this
    d.feed.running = false;
  }
  d.feed.queue->close();
  d.link.wake();
  d.tx_thread.join();
  d.rx_thread.join();
  d.link.set(nullptr);
}

void Driver::set_live(const DriverOptions & options)
{
  Impl & d = *impl_;
  d.live.set(options);
  d.feed.watchdog.set_timeout(options.command_timeout_ns);
  d.restarts.set_silent(options.board_silent_ns);
  d.link.set_reopen_wait(std::chrono::nanoseconds(options.link_wait_ns));
}

bool Driver::send(const Frame & frame, Kind kind)
{
  Impl & d = *impl_;
  std::lock_guard<std::mutex> lock(d.feed.mutex);
  if (!d.feed.running) {
    return false;
  }
  if (BoardGate::closed(d.gate.gate(frame.id))) {
    ++d.counters.refused_stopped;
    ++d.counters.boards.of(d.gate.board_of(frame.id)).refused_stopped;
    return false;
  }
  Frame accepted = frame;
  accepted.passes_gate = kind == Kind::kStop;  // a stop accepted is never thrown away
  accepted.queued_ns = steady_ns();
  // A one-off event is not kept for a later bus, the caller has to know it did not go out.
  if ((kind == Kind::kEvent && !d.link.connected()) || !d.feed.queue->push(accepted, kind)) {
    ++d.counters.events_refused;
    ++d.counters.boards.of(d.gate.board_of(frame.id)).refused_queue_full;
    return false;
  }
  // e.g. after a change of control mode the old mode's safe frames must not follow
  const auto cancels = d.options.cancels.find(frame.id);
  if (cancels != d.options.cancels.end()) {
    for (const uint16_t id : cancels->second) {
      d.feed.watchdog.forget(id);
      d.feed.queue->drop_safe(id);
      d.feed.drop_pending(id);
    }
  }
  if (kind != Kind::kEvent) {
    d.feed.drop_pending(frame.id);  // the newer command replaces it
    d.feed.watchdog.fed(frame.id, steady_ns());
  }
  return true;
}

void Driver::set_board(uint8_t node, bool enable)
{
  impl_->gate.set(node, enable);
}

bool Driver::board_enabled(uint8_t node) const
{
  return impl_->gate.enabled(node);
}

BoardCounters & Driver::board_counters(uint8_t node)
{
  return impl_->counters.boards.of(node);
}

DriverStats Driver::stats() const
{
  const Impl & d = *impl_;
  DriverStats stats;
  stats.received = d.counters.received;
  stats.sent = d.counters.sent;
  stats.send_failed = d.counters.send_failed;
  stats.events_refused = d.counters.events_refused;
  stats.replaced = d.feed.queue ? d.feed.queue->replaced() : 0;
  stats.reconnects = d.counters.reconnects;
  stats.callback_errors = d.counters.callback_errors;
  stats.refused_stopped = d.counters.refused_stopped;
  stats.ignored_stopped = d.counters.ignored_stopped;
  d.receiver.fill(stats.rx);
  d.sender.fill(stats.tx);
  for (std::size_t node = 0; node < BoardCounterTable::kNodes; ++node) {
    const BoardStats counts = d.counters.boards.of(static_cast<uint16_t>(node)).snapshot();
    if (counts.rx_frames + counts.sent + counts.replaced + counts.refused() + counts.safe_frames +
      counts.heartbeats > 0)
    {
      stats.boards[static_cast<uint8_t>(node)] = counts;
    }
  }
  {
    std::lock_guard<std::mutex> lock(d.placement.mutex);
    stats.rx_cpus = d.placement.rx_pinned;
    stats.tx_cpus = d.placement.tx_pinned;
  }
  d.link.fill(stats);
  return stats;
}

}  // namespace rover_can_bus
