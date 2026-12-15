// DirectRows: status rows made from the machine alone, for the doctor when no supervisor answers.
#pragma once

#include <string>
#include <vector>

#include "rover_can/can_supervisor/collectors/collector_set.hpp"
#include "rover_can/can_supervisor/collectors/machine_ports.hpp"
#include "rover_can/can_supervisor/links/bus_watch.hpp"
#include "rover_can/can_supervisor/status/can_summary.hpp"
#include "rover_can/can_supervisor/status/readings.hpp"

namespace rover_can::doctor
{

/// Runs the interface, controller and power collectors once, and shows them as status rows.
/**
 * The drivers, managers and boards are not read, so their rows say waiting or off; the doctor
 * leaves those checks out when it is given these rows. `runner` and `files` must outlive it.
 *
 * \code{.cpp}
 * rover_can::supervisor::BusWatch can0;
 * can0.bus = "can0";
 * can0.interface = "can0";
 * rover_can::supervisor::CollectorOptions options;
 * rover_can::supervisor::ProcessRunner runner;
 * rover_can::supervisor::FileReader files;
 * rover_can::doctor::DirectRows direct({can0}, options, runner, files);
 * const auto rows = direct.rows();
 * EXPECT_EQ(rows.back().name, "can_supervisor: overall");
 * \endcode
 */
class DirectRows
{
public:
  DirectRows(
    const std::vector<supervisor::BusWatch> & watches,
    const supervisor::CollectorOptions & options, supervisor::CommandRunner & runner,
    supervisor::DiskFiles & files, const std::string & prefix = "can_supervisor");

  /// The status rows of the machine now.
  std::vector<supervisor::Row> rows();

private:
  std::vector<supervisor::BusWatch> watches_;
  supervisor::CollectorSet collectors_;
  supervisor::CanSummary summary_;
};

}  // namespace rover_can::doctor
