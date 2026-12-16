// PowerCollector: the Pi's supply and temperature from its firmware; a supply dip resets boards.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/collectors/machine_ports.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// Decodes `vcgencmd get_throttled` and reads the SoC temperature.
/**
 * Under-voltage now is an error, the other flags and a hot SoC are warnings. Without vcgencmd the
 * firmware file and the thermal zone stand in. Where the machine is no Raspberry Pi the report is
 * n/a and says so. `runner` and `files` must outlive the collector.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::ProcessRunner runner;
 * rover_can_bus::supervisor::FileReader files;
 * rover_can_bus::supervisor::PowerCollector power(runner, files, 80.0, 3.0);
 * const rover_can_bus::supervisor::SystemReading reading = power.collect();
 * EXPECT_EQ(reading.reports.size(), 1u);
 * \endcode
 */
class PowerCollector
{
public:
  /// `temperature_warn` in degrees C; `timeout` in s for each program.
  PowerCollector(
    CommandRunner & runner, DiskFiles & files, double temperature_warn, double timeout);

  /// The SystemReading now: under_voltage is true when it happened now or since boot.
  SystemReading collect();

private:
  static void decode(int64_t flags, Values & values, std::vector<Finding> & findings);
  void hot(double temperature, Values & values, std::vector<Finding> & findings) const;
  std::optional<int64_t> flags();
  std::optional<double> temperature();
  std::optional<std::string> answer(const std::string & question);

  CommandRunner & runner_;
  DiskFiles & files_;
  double temperature_warn_;
  double timeout_;
};

}  // namespace rover_can_bus::supervisor
