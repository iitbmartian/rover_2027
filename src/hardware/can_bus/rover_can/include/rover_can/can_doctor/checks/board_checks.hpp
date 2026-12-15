// BoardChecks and PowerChecks: the checklist lines of a board row and of the system row.
#pragma once

#include <string>
#include <vector>

#include "rover_can/can_doctor/verdict.hpp"
#include "rover_can/can_supervisor/status/readings.hpp"

namespace rover_can::doctor
{

/// Turns the row of one board into its verdict. Holds no state. Used by CanDoctor.
/**
 * \code{.cpp}
 * using rover_can::supervisor::Level;
 * const rover_can::supervisor::Row row{
 *   "can_supervisor: board fr", Level::kOk, "healthy", {{"rx_rate", "50.0"}}, "fr"};
 * EXPECT_EQ(rover_can::doctor::BoardChecks::of("fr", row).front().text,
 *   "board fr: healthy, 50.0 Hz");
 * \endcode
 */
class BoardChecks
{
public:
  /// The verdicts of the board `name` from its row.
  static std::vector<Verdict> of(const std::string & name, const supervisor::Row & row);
};

/// Turns the system row into the supply's verdict. Holds no state. Used by CanDoctor.
/**
 * \code{.cpp}
 * using rover_can::supervisor::Level;
 * const rover_can::supervisor::Row row{
 *   "can_supervisor: system", Level::kError, "under-voltage now",
 *   {{"power_under_voltage_now", "true"}}, "raspberry pi"};
 * EXPECT_EQ(rover_can::doctor::PowerChecks::of(row).front().level,
 *   rover_can::doctor::VerdictLevel::kFail);
 * \endcode
 */
class PowerChecks
{
public:
  /// The verdicts of the system row; none when it holds no power values.
  static std::vector<Verdict> of(const supervisor::Row & row);
};

}  // namespace rover_can::doctor
