// DirectRows: one run of the machine collectors, shown through CanSummary.
#include "rover_can_bus/can_doctor/direct_rows.hpp"

#include <string>
#include <vector>

namespace rover_can_bus::doctor
{

DirectRows::DirectRows(
  const std::vector<supervisor::BusWatch> & watches, const supervisor::CollectorOptions & options,
  supervisor::CommandRunner & runner, supervisor::DiskFiles & files, const std::string & prefix)
: watches_(watches), collectors_(watches_, options, runner, files), summary_(prefix)
{
}

std::vector<supervisor::Row> DirectRows::rows()
{
  const supervisor::MachineReading machine = collectors_.collect(0.0, {});
  std::vector<supervisor::BusReading> buses;
  for (const supervisor::BusWatch & watch : watches_) {
    supervisor::BusReading reading;
    reading.bus = watch.bus;
    reading.interface = watch.interface;
    reading.driver_state = "waiting";
    reading.manager = "off";
    reading.boards = watch.boards;
    const auto found = machine.reports.find(watch.bus);
    if (found != machine.reports.end()) {
      reading.reports = found->second;
    }
    buses.push_back(reading);
  }
  return summary_.rows(buses, machine.system, "");
}

}  // namespace rover_can_bus::doctor
