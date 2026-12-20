// CollectorSet: every machine collector of the supervisor, switched by its setting, run together.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/machine/controller_collector.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine/interface_collector.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine/power_collector.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"
#include "rover_can_bus/can_supervisor/links/bus_watch.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// The settings of the machine collectors, from config/can_supervisor.yaml and the driver's file.
struct CollectorOptions
{
  bool interface_check = true;   ///< ip: state, bitrate, error counts against configs/
  bool controller_check = true;  ///< MCP2515 interrupts and irq thread priority
  bool power_check = true;       ///< vcgencmd get_throttled and the SoC temperature
  std::string setup_command;     ///< named in an interface mismatch
  double command_limit = 0.0;    ///< s a program may run
  double flat_after = 0.0;       ///< s of a flat interrupt count, while boards are silent
  bool kernel_log = false;       ///< also show the CAN lines of dmesg
  int64_t log_lines = 0;         ///< newest CAN lines of the kernel log
  double log_window = 0.0;       ///< s of kernel log to read
  double temperature_warn = 0.0;  ///< degrees C of the SoC
  int64_t irq_priority = 0;      ///< the driver's irq_priority, 0 leaves the thread alone
};

/// What the machine collectors found at one time.
struct MachineReading
{
  std::map<std::string, std::vector<Report>> reports;  ///< by bus: interface, then controller
  std::optional<SystemReading> system;                 ///< none with power_check off
};

/// The interface, controller and power collectors; each bus gets an interface and a controller one.
/**
 * `runner` and `files` must outlive the set.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::BusWatch can0;
 * can0.bus = "can0";
 * can0.interface = "can0";
 * rover_can_bus::supervisor::CollectorOptions options;
 * options.interface_check = false;
 * options.controller_check = false;
 * options.power_check = false;
 * rover_can_bus::supervisor::ProcessRunner runner;
 * rover_can_bus::supervisor::FileReader files;
 * rover_can_bus::supervisor::CollectorSet collectors({can0}, options, runner, files);
 * const auto reading = collectors.collect(1.0, {{"can0", false}});
 * EXPECT_TRUE(reading.reports.empty());
 * EXPECT_FALSE(reading.system.has_value());
 * \endcode
 */
class CollectorSet
{
public:
  CollectorSet(
    const std::vector<BusWatch> & watches, const CollectorOptions & options,
    CommandRunner & runner, DiskFiles & files);

  /// Every report now; `expecting_traffic` says by bus whether a board is silent.
  MachineReading collect(double now, const std::map<std::string, bool> & expecting_traffic);

private:
  std::vector<std::pair<std::string, InterfaceCollector>> interfaces_;
  std::vector<std::pair<std::string, ControllerCollector>> controllers_;
  std::optional<PowerCollector> power_;
};

}  // namespace rover_can_bus::supervisor
