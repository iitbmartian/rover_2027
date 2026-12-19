// SnapshotTrigger: when the flight recorder writes a snapshot: a new problem, at most once per
// holdoff.
#pragma once

#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// Looks at the status rows and names a new problem: a board lost or unhealthy, a bus off, a
/// driver that is not active, an under-voltage. Each problem triggers once, until it clears.
/**
 * A driver still being brought up in order (its keeper says "bringing up") counts as normal,
 * however its lifecycle state reads; it is a problem once the keeper has given up or the driver
 * has come up and fallen. A problem that appears inside the holdoff of the last snapshot waits for
 * it, so a burst of faults gives one snapshot now and one later.
 *
 * \code{.cpp}
 * using rover_can_bus::supervisor::Level;
 * rover_can_bus::supervisor::SnapshotTrigger trigger("can_supervisor", 5.0);
 * EXPECT_FALSE(trigger.check({}, 0.0).has_value());
 * const std::vector<rover_can_bus::supervisor::Row> lost{
 *   {"can_supervisor: board fr", Level::kError, "lost: no frame", {}, "fr"}};
 * EXPECT_EQ(trigger.check(lost, 1.0), "board fr lost");
 * EXPECT_FALSE(trigger.check(lost, 2.0).has_value());
 * \endcode
 */
class SnapshotTrigger
{
public:
  /// `prefix` begins every row name; `holdoff` in s between two snapshots.
  SnapshotTrigger(const std::string & prefix, double holdoff);

  /// New holdoff in s between two snapshots.
  void set_holdoff(double holdoff) {holdoff_ = holdoff;}

  /// The reason for a snapshot now, or none.
  std::optional<std::string> check(const std::vector<Row> & rows, double now);

private:
  static std::string reason(const std::string & name, const Row & row);
  static bool driver_down(const Row & row);

  std::string prefix_;
  double holdoff_;
  std::set<std::string> known_;  ///< problems seen
  std::vector<std::pair<std::string, std::string>> pending_;  ///< new ones waiting, with reason
  double last_;
};

}  // namespace rover_can_bus::supervisor
