// CanSummary: every status row of the CAN system, ending with the overall row and its reason.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/status/bus_rows.hpp"
#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// The status rows of the CAN system. Holds no state, so one object serves every call.
/**
 * A row has a level, a message and values to show. The rows come bus by bus, each bus followed
 * by its boards, then the system row, then the overall row: the worst level of all with a reason
 * in plain words such as "can1: driver inactive (left inactive); board wrist lost for 3 s", the
 * bracket being the keeper's note.
 *
 * \code{.cpp}
 * const rover_can_bus::supervisor::CanSummary summary("can_supervisor");
 * const auto rows = summary.rows({}, std::nullopt, "");
 * EXPECT_EQ(rows.back().name, "can_supervisor: overall");
 * EXPECT_EQ(rows.back().message, "0 buses and 0 boards ok");
 * \endcode
 */
class CanSummary
{
public:
  /// `prefix` begins every row name, the node's name.
  explicit CanSummary(std::string prefix);

  /// Every Row for `buses` and `system` (none: no collectors). `snapshot` is the path of the
  /// newest flight recorder snapshot, empty for none.
  std::vector<Row> rows(
    const std::vector<BusReading> & buses, const std::optional<SystemReading> & system,
    const std::string & snapshot) const;

private:
  Judged system_row(const std::optional<SystemReading> & system) const;
  static std::vector<std::string> supply_dips(
    const std::vector<BusReading> & buses, const std::optional<SystemReading> & system);
  Row overall(
    const std::vector<Row> & rows, const std::vector<std::string> & phrases, std::size_t buses,
    std::size_t boards, const std::string & snapshot) const;

  BusRows bus_rows_;
};

}  // namespace rover_can_bus::supervisor
