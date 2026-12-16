#include "rover_can_bus/can_bus/report/bus_diagnostics.hpp"

#include <algorithm>

#include "diagnostic_msgs/msg/key_value.hpp"
#include "rover_can_bus/can_bus/report/bus_verdict.hpp"
#include "rover_can_bus/can_bus/threads/cpu_affinity.hpp"
#include "rover_can_bus/can_bus/threads/steady_time.hpp"
#include "rover_can_bus/frame/interface_counters.hpp"

namespace rover_can_bus
{
namespace
{

using diagnostic_msgs::msg::DiagnosticStatus;

void add(DiagnosticStatus & status, const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = value;
  status.values.push_back(item);
}

uint8_t level_of(BusLevel level)
{
  return level == BusLevel::kOk ? DiagnosticStatus::OK :
         level == BusLevel::kWarn ? DiagnosticStatus::WARN : DiagnosticStatus::ERROR;
}

}  // namespace

void BusDiagnostics::restart()
{
  started_ns_ = last_report_ns_ = steady_ns();
  previous_refused_ = 0;
  previous_ = DriverStats{};
  previous_adapter_lost_ = adapter_lost(settings_.channel);
}

DiagnosticStatus BusDiagnostics::inactive(
  const BoardGateService & gate, const std::string & error, bool configured) const
{
  DiagnosticStatus status;
  status.name = name_ + ": " + settings_.channel;
  status.hardware_id = settings_.channel;
  add(status, "stopped", gate.stopped_list());
  const BusVerdictResult verdict = BusVerdict::inactive(error, configured);
  status.level = level_of(verdict.level);
  status.message = verdict.message;
  return status;
}

DiagnosticStatus BusDiagnostics::running(
  const DriverStats & stats, const BoardTopics & topics, const BoardGateService & gate,
  uint64_t refused, uint64_t heartbeats_sent)
{
  DiagnosticStatus status;
  status.name = name_ + ": " + settings_.channel;
  status.hardware_id = settings_.channel;
  add(status, "stopped", gate.stopped_list());
  const uint64_t lost = adapter_lost(settings_.channel);
  const int64_t now_ns = steady_ns();
  const double elapsed = std::max(1e-9, (now_ns - last_report_ns_) * 1e-9);
  const int64_t silent_ns = to_ns(settings_.silent_after);

  std::string silent;
  for (const auto & board : topics.boards()) {
    const uint64_t count = board->count.load(std::memory_order_relaxed);
    add(
      status, "board." + board->name + ".rate",
      std::to_string((count - board->reported) / elapsed));
    board->reported = count;
    // a board never heard counts from the start
    const int64_t heard = std::max(board->last_ns.load(), started_ns_);
    if (!gate.is_stopped(board->name) && now_ns - heard > silent_ns) {
      silent += (silent.empty() ? "" : ", ") + board->name;
    }
  }
  add(status, "silent", silent);
  add(status, "link.connected", stats.connected ? "true" : "false");
  add(status, "link.bus_off", stats.bus_off ? "true" : "false");
  add(status, "link.reconnects", std::to_string(stats.reconnects));
  add(status, "link.kernel_dropped", std::to_string(stats.kernel_dropped));
  add(status, "link.adapter_lost", std::to_string(lost));
  add(status, "link.error_frames", std::to_string(stats.error_frames));
  add(status, "rx.received", std::to_string(stats.received));
  add(status, "rx.ignored_stopped", std::to_string(stats.ignored_stopped));
  add(status, "rx.callback_errors", std::to_string(stats.callback_errors));
  add(status, "rx.cpus", cpu_list_text(stats.rx_cpus));
  add(status, "tx.sent", std::to_string(stats.sent));
  add(status, "tx.send_failed", std::to_string(stats.send_failed));
  add(status, "tx.refused", std::to_string(refused));
  add(status, "tx.heartbeats_sent", std::to_string(heartbeats_sent));
  add(status, "tx.events_refused", std::to_string(stats.events_refused));
  add(status, "tx.replaced", std::to_string(stats.replaced));  // latest wins: not a loss
  add(status, "tx.refused_stopped", std::to_string(stats.refused_stopped));
  add(status, "tx.cpus", cpu_list_text(stats.tx_cpus));
  add(status, "tx.latency_us_p50", std::to_string(stats.tx.latency_us_p50));
  add(status, "tx.latency_us_p99", std::to_string(stats.tx.latency_us_p99));
  add(status, "tx.latency_us_max", std::to_string(stats.tx.latency_us_max));
  add(status, "tx.queue_wait_us_p99", std::to_string(stats.tx.queue_wait_us_p99));
  if (settings_.rx_timing) {
    const RxTiming & rx = stats.rx;
    add(status, "rx.publish_us_p50", std::to_string(rx.on_frame_us_p50));
    add(status, "rx.publish_us_p99", std::to_string(rx.on_frame_us_p99));
    add(status, "rx.publish_us_p999", std::to_string(rx.on_frame_us_p999));
    add(status, "rx.publish_us_max", std::to_string(rx.on_frame_us_max));
    add(status, "rx.gap_us_p99", std::to_string(rx.gap_us_p99));
    add(status, "rx.gap_us_max", std::to_string(rx.gap_us_max));
    add(status, "rx.backlog_max", std::to_string(rx.backlog_max));
    add(status, "rx.batch_full", std::to_string(rx.batch_full));
    add(status, "rx.batches", std::to_string(rx.batches));
    add(status, "rx.batch_p50", std::to_string(rx.batch_p50));
    add(status, "rx.batch_p99", std::to_string(rx.batch_p99));
  }

  BusReading reading;
  reading.stats = stats;
  reading.previous = previous_;
  reading.adapter_lost = lost;
  reading.previous_adapter_lost = previous_adapter_lost_;
  reading.refused = refused;
  reading.previous_refused = previous_refused_;
  reading.silent = silent;
  const BusVerdictResult verdict = BusVerdict::running(reading);
  status.level = level_of(verdict.level);
  status.message = verdict.message;

  previous_ = stats;
  previous_refused_ = refused;
  previous_adapter_lost_ = lost;
  last_report_ns_ = now_ns;
  return status;
}

}  // namespace rover_can_bus
