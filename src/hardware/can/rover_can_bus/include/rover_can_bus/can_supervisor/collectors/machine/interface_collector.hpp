// InterfaceCollector: the kernel's view of one CAN interface, and whether it matches configs/.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// What configs/can/buses.yaml says one interface should be set to.
struct InterfaceExpectation
{
  std::string interface;
  int64_t bitrate = 0;     ///< bit/s
  int64_t txqueuelen = 0;  ///< frames
  int64_t restart_ms = 0;  ///< ms
};

/// Reads `ip -json -details -statistics link show` for one interface and judges it.
/**
 * Shows n/a, never a problem, where the machine has no such interface or no `ip` (a laptop). A
 * mismatch with configs/ is a warning that names the setup command, which fixes it. A rising
 * bus off count is a warning. `runner` must outlive the collector.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::ProcessRunner runner;
 * rover_can_bus::supervisor::InterfaceCollector collector(
 *   {"can_none", 500000, 4, 100}, runner, "sudo setup_can.sh", 3.0);
 * const rover_can_bus::supervisor::Report report = collector.collect();
 * EXPECT_EQ(report.level, rover_can_bus::supervisor::Level::kOk);  // n/a on a machine without it
 * \endcode
 */
class InterfaceCollector
{
public:
  /// `setup_command` is named in a mismatch; `timeout` in s for each program.
  InterfaceCollector(
    InterfaceExpectation expected, CommandRunner & runner, std::string setup_command,
    double timeout);

  /// The Report for the interface now.
  Report collect();

private:
  static Report not_available(const std::string & reason);
  std::optional<std::string> qdisc_drops();
  std::vector<Finding> problems(bool up, const Values & values);
  std::vector<Finding> bus_off_rising(const Values & values);

  InterfaceExpectation expected_;
  CommandRunner & runner_;
  std::string setup_;
  double timeout_;
  std::optional<int64_t> last_bus_off_;
};

}  // namespace rover_can_bus::supervisor
