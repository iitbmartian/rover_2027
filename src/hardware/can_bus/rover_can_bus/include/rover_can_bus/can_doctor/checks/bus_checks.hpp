// BusChecks: the checklist lines of one bus row: interface, driver, manager, bus state, controller.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/can_doctor/verdict.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::doctor
{

/// Turns the row of one bus into verdicts. Holds no state. Used by CanDoctor, see its example.
/**
 * \code{.cpp}
 * rover_can_bus::supervisor::Row row;
 * row.values.set("driver", "active");
 * row.values.set("manager", "alive");
 * const auto found = rover_can_bus::doctor::BusChecks::of("can0", row, false);
 * EXPECT_EQ(found.front().text, "can0: driver active");
 * \endcode
 */
class BusChecks
{
public:
  /// The verdicts of `row`; with `direct` (no supervisor) the driver and manager are left out.
  static std::vector<Verdict> of(
    const std::string & bus, const supervisor::Row & row, bool direct);

private:
  static std::vector<Verdict> interface(const std::string & bus, const supervisor::Row & row);
  static std::vector<Verdict> driver(const std::string & bus, const supervisor::Row & row);
  static std::vector<Verdict> manager(const std::string & bus, const supervisor::Row & row);
  static std::vector<Verdict> bus_state(const std::string & bus, const supervisor::Row & row);
  static std::vector<Verdict> controller(const std::string & bus, const supervisor::Row & row);
};

}  // namespace rover_can_bus::doctor
