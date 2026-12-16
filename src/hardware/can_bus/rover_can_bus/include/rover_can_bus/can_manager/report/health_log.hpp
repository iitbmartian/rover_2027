// The manager's log file: a CSV row for each health change, command and rate window. Needs rclcpp
// for the warning when a row cannot be written.
#pragma once

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_manager/health/frame_tally.hpp"
#include "rover_can_bus/can_manager/report/csv_log.hpp"

namespace rover_can_bus
{

// Rows of event, board, state, rx and tx counts of the last window, and a detail text. Without a
// folder nothing is written. Throws std::invalid_argument for a bad size limit.
//
// Example (inside the node):
//   HealthLog log(*this, settings.log_dir, settings.log_max_bytes, settings.log_files, 5.0);
//   log.row("health", "fr", "healthy", nullptr, nullptr, "frames arriving");
//   log.flush();
class HealthLog
{
public:
  // folder empty: no log file.
  // warn_period: s between two repeats of the warning about a row that could not be written.
  HealthLog(
    rclcpp::Node & node, const std::string & folder, int64_t max_bytes, int64_t files,
    double warn_period);

  // rx and tx may be null: their columns stay empty.
  void row(
    const std::string & event, const std::string & board, const std::string & state,
    const Tally * rx, const Tally * tx, const std::string & detail);

  void flush();

  // From the next row on. Throw std::invalid_argument for a bad size limit.
  void set_limits(int64_t max_bytes, int64_t files);
  void set_warn_period(double seconds) {warn_period_ms_ = static_cast<int64_t>(seconds * 1000.0);}

  // The file, empty when there is none.
  std::string path() const {return log_ ? log_->path() : std::string();}
  bool enabled() const {return static_cast<bool>(log_);}

private:
  rclcpp::Node & node_;
  int64_t warn_period_ms_;
  std::unique_ptr<CsvLog> log_;
};

}  // namespace rover_can_bus
