// ControllerCollector: the MCP2515 of a Pi as the kernel shows it: interrupts, irq thread, log.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// Settings of a ControllerCollector.
struct ControllerOptions
{
  int64_t irq_priority = 0;  ///< the driver's irq_priority; 0 leaves the thread alone
  double flat_after = 0.0;   ///< s of a flat interrupt count, while boards are silent, that warns
  bool kernel_log = false;   ///< also read the kernel log (it can need permission)
  int64_t log_lines = 0;     ///< newest CAN lines of the log to show; 0 shows all
  double log_window = 0.0;   ///< s of the log to read
  double timeout = 0.0;      ///< s each program (ps, dmesg) may run
};

/// Reads /proc/interrupts, `ps` and, when kernel_log is on, `dmesg` for one CAN interface.
/**
 * A rising interrupt count shows the chip talks; a flat one while boards are silent means the
 * chip is silent too (wiring, crystal or interrupt pin). The irq thread priority is compared with
 * the driver's irq_priority. Everything is n/a, not a problem, on a machine without an MCP2515.
 * `files` and `runner` must outlive the collector. Times are seconds of a steady clock.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::FileReader files;
 * rover_can_bus::supervisor::ProcessRunner runner;
 * rover_can_bus::supervisor::ControllerCollector collector(
 *   "can0", files, runner, {85, 5.0, false, 5, 60.0, 3.0});
 * const rover_can_bus::supervisor::Report report = collector.collect(12.0, true);
 * EXPECT_TRUE(report.values.has("ctrl_interrupts"));
 * \endcode
 */
class ControllerCollector
{
public:
  /// `interface` is the kernel's name, looked for in log lines.
  ControllerCollector(
    std::string interface, DiskFiles & files, CommandRunner & runner, ControllerOptions options);

  /// The Report now; `expecting_traffic` is true while a board is lost or unhealthy.
  Report collect(double now, bool expecting_traffic);

private:
  Values interrupts(double now, bool expecting_traffic, std::vector<Finding> & problems);
  Values priority(std::vector<Finding> & problems);
  std::string kernel_log();

  std::string interface_;
  DiskFiles & files_;
  CommandRunner & runner_;
  ControllerOptions options_;
  std::optional<int64_t> count_;
  double count_time_ = 0.0;
  double moved_at_ = 0.0;
};

}  // namespace rover_can_bus::supervisor
