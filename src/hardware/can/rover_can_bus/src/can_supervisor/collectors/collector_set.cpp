// CollectorSet: one interface and one controller collector per bus, one power collector.
#include "rover_can_bus/can_supervisor/collectors/collector_set.hpp"

#include <map>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

CollectorSet::CollectorSet(
  const std::vector<BusWatch> & watches, const CollectorOptions & options,
  CommandRunner & runner, DiskFiles & files)
{
  for (const BusWatch & watch : watches) {
    if (options.interface_check) {
      const InterfaceExpectation expected{
        watch.interface, watch.bitrate, watch.txqueuelen, watch.restart_ms};
      interfaces_.emplace_back(
        watch.bus,
        InterfaceCollector(expected, runner, options.setup_command, options.command_limit));
    }
    if (options.controller_check) {
      const ControllerOptions controller{
        options.irq_priority, options.flat_after, options.kernel_log, options.log_lines,
        options.log_window, options.command_limit};
      controllers_.emplace_back(
        watch.bus, ControllerCollector(watch.interface, files, runner, controller));
    }
  }
  if (options.power_check) {
    power_.emplace(runner, files, options.temperature_warn, options.command_limit);
  }
}

MachineReading CollectorSet::collect(
  double now, const std::map<std::string, bool> & expecting_traffic)
{
  MachineReading reading;
  for (auto & [bus, collector] : interfaces_) {
    reading.reports[bus].push_back(collector.collect());
  }
  for (auto & [bus, collector] : controllers_) {
    const auto silent = expecting_traffic.find(bus);
    const bool expecting = silent != expecting_traffic.end() && silent->second;
    reading.reports[bus].push_back(collector.collect(now, expecting));
  }
  if (power_) {
    reading.system = power_->collect();
  }
  return reading;
}

}  // namespace rover_can_bus::supervisor
