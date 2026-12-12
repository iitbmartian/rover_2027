#include "rover_can/driver.hpp"

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <iterator>
#include <utility>

#include "rover_can/cpu_affinity.hpp"
#include "rover_can/histogram.hpp"

namespace rover_can
{
namespace
{

using Clock = std::chrono::steady_clock;
using std::chrono::duration_cast;
using std::chrono::nanoseconds;

constexpr auto kRetryPause = std::chrono::microseconds(200);  // about one frame at 500 kbit/s
constexpr auto kRetryFor = std::chrono::milliseconds(20);
constexpr auto kReportEvery = std::chrono::seconds(1);
constexpr auto kSafeRetryEvery = std::chrono::milliseconds(100);  // leaves room for other frames
constexpr int kReceiveWaitMs = 50;  // how long stop() may wait for the receive thread

int64_t now_ns()
{
  return std::chrono::duration_cast<nanoseconds>(Clock::now().time_since_epoch()).count();
}

// One opened bus. Shared, so the receive thread keeps it alive while the send thread replaces it.
struct Link
{
  explicit Link(std::unique_ptr<Bus> opened)
  : bus(std::move(opened)) {}
  std::unique_ptr<Bus> bus;
  std::atomic<bool> lost{false};
};

// Adds frames, replacing those of the same id.
void merge(std::vector<Frame> & into, const std::vector<Frame> & from)
{
  for (const Frame & frame : from) {
    const auto same = std::find_if(
      into.begin(), into.end(), [&frame](const Frame & f) {return f.id == frame.id;});
    if (same == into.end()) {
      into.push_back(frame);
    } else {
      *same = frame;
    }
  }
}

}  // namespace

bool set_realtime_priority(int priority)
{
  sched_param param{};
  param.sched_priority = std::clamp(
    priority, sched_get_priority_min(SCHED_FIFO), sched_get_priority_max(SCHED_FIFO));
  return pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0;
}

struct Driver::Impl
{
  Impl(
    DriverOptions o, std::vector<SafeRule> rules, BusFactory f, FrameCallback frame,
    LogCallback log)
  : options(o), factory(std::move(f)), on_frame(std::move(frame)), warn(std::move(log)),
    watchdog(o.command_timeout_ns, std::move(rules)) {}

  const DriverOptions options;
  const BusFactory factory;
  const FrameCallback on_frame;
  const LogCallback warn;
  CommandWatchdog watchdog;

  std::mutex lifecycle_mutex;  // start and stop
  std::thread rx_thread;
  std::thread tx_thread;

  // Keeps "a command arrived" and "a command is silent" from crossing, so a safe frame never
  // replaces a newer command. Also guards pending_safe while running.
  std::mutex feed_mutex;
  std::unique_ptr<TxQueue> queue;
  std::atomic<bool> running{false};

  mutable std::mutex link_mutex;  // never held while sending, receiving, opening or logging
  std::condition_variable link_changed;
  std::shared_ptr<Link> link;
  uint64_t old_dropped = 0;  // counts of buses already closed
  uint64_t old_error_frames = 0;

  std::atomic<uint64_t> received{0};
  std::atomic<uint64_t> sent{0};
  std::atomic<uint64_t> send_failed{0};
  std::atomic<uint64_t> events_refused{0};
  std::atomic<uint64_t> reconnects{0};
  std::atomic<uint64_t> callback_errors{0};
  std::atomic<uint64_t> refused_stopped{0};
  std::atomic<uint64_t> ignored_stopped{0};
  // One per board: odd while it is stopped, and different after every change, so that a frame being
  // retried can tell. Written with feed_mutex held, read without a lock.
  alignas(64) std::array<std::atomic<uint32_t>, kMaxId + 1> gates{};  // away from the counters
  // One per board: when its newest frame arrived (steady clock, ns), 0: none yet. The receive
  // thread writes it; a lost bus and a stopped board set it back to 0, so that their silence is no
  // restart.
  alignas(64) std::array<std::atomic<int64_t>, kMaxId + 1> heard_ns{};
  std::atomic<bool> rx_priority_refused{false};
  std::atomic<bool> rx_pin_refused{false};
  mutable std::mutex pinned_mutex;
  std::vector<int> rx_pinned;  // what the threads managed to pin themselves to
  std::vector<int> tx_pinned;

  // Written by the receive thread only, read by stats().
  Log2Histogram on_frame_ns;
  Log2Histogram gap_ns;
  Log2Histogram batch_sizes;
  std::atomic<uint64_t> backlog_max{0};
  std::atomic<uint64_t> batch_full{0};

  std::vector<Frame> pending_safe;  // not sent yet, see feed_mutex

  // Only the send thread (and start() before it runs) touches these.
  Clock::time_point next_safe;
  std::string open_error;
  Clock::time_point next_open;
  Clock::time_point next_report;
  uint64_t reported_failed = 0;
  uint64_t reported_refused = 0;
  uint64_t reported_errors = 0;

  uint16_t board_of(uint16_t id) const
  {
    return static_cast<uint16_t>((id & kMaxId) >> options.id_shift);
  }

  uint32_t gate(uint16_t id) const {return gates[board_of(id)].load(std::memory_order_relaxed);}

  static bool closed(uint32_t gate) {return (gate & 1U) != 0;}

  // The watchdog's safe frames of the boards that run.
  std::vector<Frame> open_safe() const
  {
    auto frames = watchdog.all_safe();
    frames.erase(
      std::remove_if(
        frames.begin(), frames.end(), [this](const Frame & f) {return closed(gate(f.id));}),
      frames.end());
    return frames;
  }

  // A frame of this board just arrived. After board_silent_ns without one the board has restarted:
  // what waits for it was meant for the board before, so it goes and only newer commands are sent.
  void board_heard(uint16_t board)
  {
    const int64_t now = now_ns();
    const int64_t before = heard_ns[board].exchange(now, std::memory_order_relaxed);
    if (options.board_silent_ns > 0 && before != 0 && now - before > options.board_silent_ns) {
      std::lock_guard<std::mutex> lock(feed_mutex);
      queue->drop_board(board);
    }
  }

  // With feed_mutex held, the board's gate just closed: what waits for it goes, its safe frames
  // (and stops given up on a busy bus) are queued as stops that pass the gate.
  void say_goodbye(uint8_t node)
  {
    const auto of_board = [this, node](const Frame & f) {return board_of(f.id) == node;};
    std::vector<Frame> last = watchdog.all_safe();
    last.erase(std::remove_if(last.begin(), last.end(), std::not_fn(of_board)), last.end());
    std::vector<Frame> waiting;
    std::copy_if(pending_safe.begin(), pending_safe.end(), std::back_inserter(waiting), of_board);
    merge(last, waiting);
    pending_safe.erase(
      std::remove_if(pending_safe.begin(), pending_safe.end(), of_board), pending_safe.end());
    queue->drop_board(node);
    for (Frame & frame : last) {
      frame.passes_gate = true;
      queue->push(frame, Kind::kStop);
    }
  }

  std::shared_ptr<Link> current() const
  {
    std::lock_guard<std::mutex> lock(link_mutex);
    return link;
  }

  void set_link(std::shared_ptr<Link> next)
  {
    {
      std::lock_guard<std::mutex> lock(link_mutex);
      if (link) {
        old_dropped += link->bus->dropped();
        old_error_frames += link->bus->error_frames();
      }
      link.swap(next);
    }
    link_changed.notify_all();
  }

  bool connected() const
  {
    std::lock_guard<std::mutex> lock(link_mutex);
    return link && !link->lost;
  }

  // With feed_mutex held.
  void drop_pending(uint16_t id)
  {
    pending_safe.erase(
      std::remove_if(
        pending_safe.begin(), pending_safe.end(), [id](const Frame & f) {return f.id == id;}),
      pending_safe.end());
  }

  std::shared_ptr<Link> open()
  {
    std::string why;
    auto bus = factory(why);
    if (!bus) {
      if (why != open_error) {  // once, not at every attempt
        open_error = why;
        warn("cannot open the bus: " + why);
      }
      return nullptr;
    }
    open_error.clear();
    return std::make_shared<Link>(std::move(bus));
  }

  void reconnect()
  {
    auto opened = open();
    if (!opened) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(feed_mutex);
      // The boards may have heard nothing for a while: start safe, and forget the commands older
      // than command_timeout. The newest younger one of each id goes out after the safe frames.
      merge(pending_safe, open_safe());
      watchdog.reset();
      watchdog.due(now_ns());  // starts the timers, the frames are already pending
      for (const uint16_t id : queue->keep_commands_since(now_ns() - options.command_timeout_ns)) {
        drop_pending(id);  // as in send(): the newer command replaces the safe frame
        watchdog.fed(id, now_ns());
      }
      for (auto & heard : heard_ns) {
        // the bus was silent, the boards did not restart
        heard.store(0, std::memory_order_relaxed);
      }
    }
    next_safe = Clock::time_point();
    ++reconnects;
    set_link(std::move(opened));
    warn("bus reopened");
  }

  // Sends one frame, waiting out a full transmit queue. False when it was given up. A droppable
  // frame (command or event) is discarded when a stop for its board passes it. A frame for a board
  // that is stopped, or was meanwhile, is discarded too unless it passes the gate.
  bool transmit(Link & to, const Frame & frame, bool droppable, bool let_stops_pass = true)
  {
    const auto give_up = Clock::now() + kRetryFor;
    const uint32_t at_entry = gate(frame.id);
    while (!to.lost) {
      Frame stop;
      if (let_stops_pass && queue->has_stop() && queue->pop(stop, nanoseconds(0))) {
        const bool stopped = transmit_stop(to, stop, false);
        if (droppable && stop.id >> options.id_shift == frame.id >> options.id_shift) {
          return true;
        }
        if (stop.id == frame.id) {
          return stopped;  // the stop replaces it
        }
        continue;
      }
      if (!frame.passes_gate && (closed(at_entry) || gate(frame.id) != at_entry)) {
        return true;
      }
      const SendResult result = to.bus->send(frame);
      if (result == SendResult::kSent) {
        ++sent;
        return true;
      }
      if (result == SendResult::kLost) {
        to.lost = true;
      } else if (Clock::now() >= give_up) {
        break;
      } else {
        std::this_thread::sleep_for(kRetryPause);
      }
    }
    ++send_failed;
    return false;
  }

  // A stop is never thrown away: a lost bus keeps it for the next one, a bus that stays busy leaves
  // it with the safe frames, which are tried again until sent.
  bool transmit_stop(Link & to, const Frame & stop, bool let_stops_pass = true)
  {
    const bool done = transmit(to, stop, false, let_stops_pass);
    if (!done && to.lost) {
      queue->requeue_stop(stop);
    } else if (!done) {
      std::lock_guard<std::mutex> lock(feed_mutex);
      merge(pending_safe, {stop});
    }
    return done;
  }

  bool transmit_queued(Link & to, const Frame & frame, Kind kind)
  {
    return kind == Kind::kStop ? transmit_stop(to, frame) : transmit(to, frame, true);
  }

  // One try for each pending safe frame. What is given up stays for a later try. Not held while
  // sending, so send() may remove frames meanwhile.
  void send_pending(Link & to)
  {
    if (Clock::now() < next_safe) {
      return;
    }
    std::size_t i = 0;
    while (!to.lost) {
      Frame safe;
      {
        std::lock_guard<std::mutex> lock(feed_mutex);
        if (i >= pending_safe.size()) {
          break;
        }
        safe = pending_safe[i];
      }
      const bool done = transmit(to, safe, false);
      std::lock_guard<std::mutex> lock(feed_mutex);
      if (done) {
        drop_pending(safe.id);
      } else if (i < pending_safe.size() && pending_safe[i].id == safe.id) {
        ++i;
      }
    }
    // after a lost bus reconnect() resets this, so the next bus gets them at once
    next_safe = i > 0 ? Clock::now() + kSafeRetryEvery : Clock::time_point();
  }

  // Warnings for what the other threads only count.
  void report(bool now)
  {
    if (!now && Clock::now() < next_report) {
      return;
    }
    bool said = false;
    const auto say = [this, &said](uint64_t total, uint64_t & before, const char * what) {
        if (total != before) {
          warn(std::to_string(total - before) + what);
          before = total;
          said = true;
        }
      };
    say(send_failed, reported_failed, " frames could not be sent");
    say(events_refused, reported_refused, " frames refused, event queue full or bus lost");
    say(callback_errors, reported_errors, " received frames raised an exception");
    if (rx_priority_refused.exchange(false)) {
      warn("no permission for SCHED_FIFO, receive thread runs at normal priority");
    }
    if (rx_pin_refused.exchange(false)) {
      warn(
        "receive thread could not be pinned to cpus " + cpu_list_text(options.rx_cpus) +
        ", runs unpinned");
    }
    if (said) {
      next_report = Clock::now() + kReportEvery;
    }
  }

  static uint64_t since(Clock::time_point from)
  {
    return static_cast<uint64_t>(
      std::max<int64_t>(0, duration_cast<nanoseconds>(Clock::now() - from).count()));
  }

  // Frames that waited when the thread came back to read: those it took, and more if the socket
  // is still not empty (only asked when the batch was full, so it costs nothing otherwise).
  void record_batch(const Bus & bus, std::size_t size, std::size_t most)
  {
    batch_sizes.record(size);
    uint64_t waiting = size;
    if (size >= most) {
      ++batch_full;
      if (bus.more_waiting()) {
        ++waiting;
      }
    }
    if (waiting > backlog_max.load(std::memory_order_relaxed)) {
      backlog_max = waiting;
    }
  }

  void receive_loop()
  {
    if (options.rx_priority > 0 && !set_realtime_priority(options.rx_priority)) {
      rx_priority_refused = true;  // logged by the send thread
    }
    if (!options.rx_cpus.empty()) {
      if (set_thread_affinity(options.rx_cpus)) {
        std::lock_guard<std::mutex> lock(pinned_mutex);
        rx_pinned = options.rx_cpus;
      } else {
        rx_pin_refused = true;  // logged by the send thread
      }
    }
    const std::size_t batch_size = std::max<std::size_t>(options.rx_batch, 1);
    std::vector<Frame> batch;
    batch.reserve(batch_size);
    Clock::time_point left;  // end of the last receive()
    bool have_left = false;
    while (running) {
      std::shared_ptr<Link> from;
      {
        std::unique_lock<std::mutex> lock(link_mutex);
        if (!link || link->lost) {
          link_changed.wait_for(lock, std::chrono::milliseconds(10));
          have_left = false;
          continue;
        }
        from = link;
      }
      batch.clear();
      const bool timing = options.rx_timing;
      if (timing && have_left) {
        gap_ns.record(since(left));
      }
      if (!from->bus->receive(batch, batch_size, kReceiveWaitMs)) {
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
        ++received;
        if (closed(gate(frame.id))) {
          ++ignored_stopped;
          continue;
        }
        board_heard(board_of(frame.id));
        const auto begun = timing ? Clock::now() : Clock::time_point{};
        try {
          on_frame(frame);
        } catch (...) {  // one bad frame must not end reception
          ++callback_errors;
        }
        if (timing) {
          on_frame_ns.record(since(begun));
        }
      }
    }
  }

  void send_loop()
  {
    if (options.tx_priority > 0 && !set_realtime_priority(options.tx_priority)) {
      warn("no permission for SCHED_FIFO, send thread runs at normal priority");
    }
    if (!options.tx_cpus.empty()) {
      if (set_thread_affinity(options.tx_cpus)) {
        std::lock_guard<std::mutex> lock(pinned_mutex);
        tx_pinned = options.tx_cpus;
      } else {
        warn(
          "send thread could not be pinned to cpus " + cpu_list_text(options.tx_cpus) +
          ", runs unpinned");
      }
    }
    // Often enough that a silent command is noticed well within its timeout.
    const nanoseconds tick(
      std::clamp<int64_t>(options.command_timeout_ns / 10, 1000000, 10000000));
    while (running) {
      report(false);
      auto to = current();
      if (to && to->lost) {
        warn("bus lost");
        std::size_t dropped = 0;
        {
          std::lock_guard<std::mutex> lock(feed_mutex);  // no event slips in behind the clearing
          set_link(nullptr);
          dropped = queue->clear_events();  // one-off, must not be replayed later
        }
        if (dropped > 0) {
          warn(std::to_string(dropped) + " waiting events dropped, bus lost");
        }
        to.reset();
        next_open = Clock::now() + nanoseconds(options.reconnect_ns);
      }
      if (!to) {
        if (Clock::now() >= next_open) {
          next_open = Clock::now() + nanoseconds(options.reconnect_ns);
          reconnect();
        } else {
          std::unique_lock<std::mutex> lock(link_mutex);
          link_changed.wait_for(lock, tick, [this] {return !running;});
        }
        continue;
      }

      send_pending(*to);
      if (to->lost) {
        continue;
      }

      {
        std::lock_guard<std::mutex> lock(feed_mutex);
        for (const Frame & safe : watchdog.due(now_ns())) {
          if (!closed(gate(safe.id))) {
            queue->push_safe(safe);
          }
        }
      }
      Frame frame;
      Kind kind;
      if (queue->pop(frame, tick, &kind)) {
        transmit_queued(*to, frame, kind);
      }
    }
    leave();
  }

  // Waiting stops, then every safe frame. Waiting events (e.g. a closed loop request) are dropped:
  // nothing may start a board while the driver leaves.
  void leave()
  {
    queue->clear_events();
    auto to = current();
    if (!to || to->lost) {
      to = open();  // one more try, the boards should not be left running
      if (to) {
        set_link(to);
      }
    }
    if (to) {
      queue->clear_commands();
      Frame frame;
      Kind kind;
      while (queue->pop(frame, nanoseconds(0), &kind)) {
        if (!transmit_queued(*to, frame, kind)) {
          break;  // a stuck bus: do not spend the time on a full queue
        }
      }
      merge(pending_safe, open_safe());
      for (const Frame & safe : pending_safe) {
        transmit(*to, safe, false);
      }
    }
    if (!to || to->lost) {
      warn("bus lost while stopping, safe frames may not have been sent");
    }
    report(true);
  }
};

Driver::Driver(
  DriverOptions options, std::vector<SafeRule> safe_rules, BusFactory factory,
  FrameCallback on_frame, LogCallback warn)
: impl_(std::make_unique<Impl>(
      options, std::move(safe_rules), std::move(factory), std::move(on_frame), std::move(warn))) {}

Driver::~Driver()
{
  stop();
}

void Driver::start()
{
  Impl & d = *impl_;
  std::lock_guard<std::mutex> lifecycle(d.lifecycle_mutex);
  if (d.running) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(d.pinned_mutex);
    d.rx_pinned.clear();
    d.tx_pinned.clear();
  }
  d.open_error.clear();
  d.next_report = Clock::time_point();
  d.next_open = Clock::now() + nanoseconds(d.options.reconnect_ns);
  // Opened here, before any command can be accepted, so the safe frames are the first ones.
  d.set_link(d.open());
  {
    std::lock_guard<std::mutex> lock(d.feed_mutex);
    d.queue = std::make_unique<TxQueue>(d.options.event_queue, d.options.id_shift);
    d.next_safe = Clock::time_point();
    d.watchdog.reset();
    d.pending_safe = d.current() ? d.open_safe() : std::vector<Frame>();
    d.watchdog.due(now_ns());
    d.running = true;
  }
  d.rx_thread = std::thread([&d] {d.receive_loop();});
  d.tx_thread = std::thread([&d] {d.send_loop();});
}

void Driver::stop()
{
  Impl & d = *impl_;
  std::lock_guard<std::mutex> lifecycle(d.lifecycle_mutex);
  if (!d.running) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(d.feed_mutex);  // no send() is accepted after this
    d.running = false;
  }
  d.queue->close();
  d.link_changed.notify_all();
  d.tx_thread.join();
  d.rx_thread.join();
  d.set_link(nullptr);
}

bool Driver::send(const Frame & frame, Kind kind)
{
  Impl & d = *impl_;
  std::lock_guard<std::mutex> lock(d.feed_mutex);
  if (!d.running) {
    return false;
  }
  if (Impl::closed(d.gate(frame.id))) {
    ++d.refused_stopped;
    return false;
  }
  Frame accepted = frame;
  accepted.passes_gate = kind == Kind::kStop;  // a stop accepted is never thrown away
  // A one-off event is not kept for a later bus, the caller has to know it did not go out.
  if ((kind == Kind::kEvent && !d.connected()) || !d.queue->push(accepted, kind)) {
    ++d.events_refused;
    return false;
  }
  // e.g. after a change of control mode the old mode's safe frames must not follow
  const auto cancels = d.options.cancels.find(frame.id);
  if (cancels != d.options.cancels.end()) {
    for (const uint16_t id : cancels->second) {
      d.watchdog.forget(id);
      d.queue->drop_safe(id);
      d.drop_pending(id);
    }
  }
  if (kind != Kind::kEvent) {
    d.drop_pending(frame.id);  // the newer command replaces it
    d.watchdog.fed(frame.id, now_ns());
  }
  return true;
}

void Driver::set_board(uint8_t node, bool enable)
{
  Impl & d = *impl_;
  std::lock_guard<std::mutex> lock(d.feed_mutex);
  std::atomic<uint32_t> & gate = d.gates[node];
  if (Impl::closed(gate.load()) != enable) {
    return;  // already so
  }
  if (enable) {
    d.watchdog.reset_board(node, d.options.id_shift);  // old commands are forgotten
    ++gate;
    return;
  }
  ++gate;
  d.heard_ns[node].store(0, std::memory_order_relaxed);  // starting it again is no restart
  if (d.running) {
    d.say_goodbye(node);
  }
}

bool Driver::board_enabled(uint8_t node) const
{
  return !Impl::closed(impl_->gates[node].load(std::memory_order_relaxed));
}

DriverStats Driver::stats() const
{
  const Impl & d = *impl_;
  DriverStats stats;
  stats.received = d.received;
  stats.sent = d.sent;
  stats.send_failed = d.send_failed;
  stats.events_refused = d.events_refused;
  stats.replaced = d.queue ? d.queue->replaced() : 0;
  stats.reconnects = d.reconnects;
  stats.callback_errors = d.callback_errors;
  stats.refused_stopped = d.refused_stopped;
  stats.ignored_stopped = d.ignored_stopped;
  const auto us = [](uint64_t ns) {return static_cast<double>(ns) / 1000.0;};
  stats.rx.on_frame_us_p50 = us(d.on_frame_ns.percentile(0.5));
  stats.rx.on_frame_us_p99 = us(d.on_frame_ns.percentile(0.99));
  stats.rx.on_frame_us_p999 = us(d.on_frame_ns.percentile(0.999));
  stats.rx.on_frame_us_max = us(d.on_frame_ns.max());
  stats.rx.gap_us_p99 = us(d.gap_ns.percentile(0.99));
  stats.rx.gap_us_max = us(d.gap_ns.max());
  stats.rx.backlog_max = d.backlog_max;
  stats.rx.batches = d.batch_sizes.count();
  stats.rx.batch_full = d.batch_full;
  stats.rx.batch_p50 = d.batch_sizes.percentile(0.5);
  stats.rx.batch_p99 = d.batch_sizes.percentile(0.99);
  {
    std::lock_guard<std::mutex> lock(d.pinned_mutex);
    stats.rx_cpus = d.rx_pinned;
    stats.tx_cpus = d.tx_pinned;
  }
  std::lock_guard<std::mutex> lock(d.link_mutex);
  stats.kernel_dropped = d.old_dropped;
  stats.error_frames = d.old_error_frames;
  if (d.link) {
    stats.kernel_dropped += d.link->bus->dropped();
    stats.error_frames += d.link->bus->error_frames();
    stats.connected = !d.link->lost;
    stats.bus_off = d.link->bus->bus_off();
  }
  return stats;
}

}  // namespace rover_can
