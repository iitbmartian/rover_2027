#include "rover_can_bus/can_manager/report/health_log.hpp"

#include <vector>

#include "rover_can_bus/common/clock_time.hpp"

namespace rover_can_bus
{
HealthLog::HealthLog(
  rclcpp::Node & node, const std::string & folder, int64_t max_bytes, int64_t files,
  double warn_period)
: node_(node), warn_period_ms_(static_cast<int64_t>(warn_period * 1000.0))
{
  if (!folder.empty()) {
    log_ = std::make_unique<CsvLog>(
      folder, "can_manager",
      std::vector<std::string>{
        "time", "event", "board", "state", "rx_frames", "rx_bytes", "tx_frames", "tx_bytes",
        "detail"},
      max_bytes, files);
  }
}

void HealthLog::row(
  const std::string & event, const std::string & board, const std::string & state,
  const Tally * rx, const Tally * tx, const std::string & detail)
{
  if (!log_) {
    return;
  }
  const auto count = [](const Tally * tally, bool bytes) {
      return tally ? std::to_string(bytes ? tally->recent_bytes : tally->recent_frames) : "";
    };
  if (!log_->write(
      {utc_text(system_ns()), event, board, state, count(rx, false), count(rx, true),
        count(tx, false), count(tx, true), detail}))
  {
    RCLCPP_WARN_THROTTLE(
      node_.get_logger(), *node_.get_clock(), warn_period_ms_, "log: %s", log_->error().c_str());
  }
}

void HealthLog::set_limits(int64_t max_bytes, int64_t files)
{
  if (log_) {
    log_->set_limits(max_bytes, files);
  }
}

void HealthLog::flush()
{
  if (log_) {
    log_->flush();
  }
}

}  // namespace rover_can_bus
