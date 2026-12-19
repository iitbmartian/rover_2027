// StatusText: the status rows as plain text, for the answer to `status` and a snapshot's report.
#pragma once

#include <set>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// Formats Rows as lines, one per row, with the values below for a report. Holds no state.
/**
 * \code{.cpp}
 * using rover_can_bus::supervisor::Level;
 * const std::vector<rover_can_bus::supervisor::Row> rows{
 *   {"can_supervisor: overall", Level::kOk, "all ok", {}, ""}};
 * const auto lines = rover_can_bus::supervisor::StatusText::lines(rows, "can_supervisor");
 * EXPECT_EQ(lines.front(), "ok     overall: all ok");
 * \endcode
 */
class StatusText
{
public:
  /// One line per row, the level padded to 6 characters. `boards` (names) and `bus` limit the
  /// rows; the overall row stays. A board's row is kept when its name is in `boards`, or, with
  /// only a bus given, when its `bus` value is that bus.
  static std::vector<std::string> lines(
    const std::vector<Row> & rows, const std::string & prefix,
    const std::set<std::string> & boards = {}, const std::string & bus = "");

  /// Every row with its values indented below it, for the report of a snapshot.
  static std::string report(const std::vector<Row> & rows, const std::string & prefix);

private:
  static bool kept(
    const std::string & name, const Row & row, const std::set<std::string> & boards,
    const std::string & bus);
};

}  // namespace rover_can_bus::supervisor
