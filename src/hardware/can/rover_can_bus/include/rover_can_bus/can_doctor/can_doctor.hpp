// CanDoctor: the checklist of `rover can doctor`, made from the status rows of can/status.
#pragma once

#include <string>
#include <vector>

#include "rover_can_bus/can_doctor/verdict.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::doctor
{

/// Turns the Rows of can/status into a checklist. Holds no state.
/**
 * With `direct` set, the rows come from the machine collectors alone (no supervisor was there), so
 * the checks of drivers, managers and boards are replaced by one warning.
 *
 * \code{.cpp}
 * const rover_can_bus::doctor::CanDoctor doctor("can_supervisor");
 * const std::vector<rover_can_bus::doctor::Verdict> verdicts{
 *   {rover_can_bus::doctor::VerdictLevel::kPass, "can0: driver active", ""}};
 * EXPECT_EQ(rover_can_bus::doctor::CanDoctor::exit_code(verdicts), 0);
 * EXPECT_EQ(rover_can_bus::doctor::CanDoctor::lines(verdicts).front(), "PASS can0: driver active");
 * \endcode
 */
class CanDoctor
{
public:
  /// `prefix` is the node name that begins every row name; the doctor strips "<prefix>: ".
  explicit CanDoctor(const std::string & prefix);

  /// The verdicts for `rows`: buses first, then boards, then the machine.
  std::vector<Verdict> verdicts(
    const std::vector<supervisor::Row> & rows,
    bool direct = false) const;

  /// 1 when any check failed, else 0.
  static int exit_code(const std::vector<Verdict> & verdicts);

  /// The text lines: "LEVEL text -> fix".
  static std::vector<std::string> lines(const std::vector<Verdict> & verdicts);

private:
  std::string prefix_;
};

}  // namespace rover_can_bus::doctor
