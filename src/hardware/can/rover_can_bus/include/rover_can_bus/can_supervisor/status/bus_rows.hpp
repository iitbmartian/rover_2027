// BusRows: the status row of one bus and the rows of its boards, each with its phrases.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/status/readings.hpp"

namespace rover_can_bus::supervisor
{

/// A row and the phrases it adds to the overall reason.
struct Judged
{
  Row row;
  std::vector<std::string> phrases;
};

/// Judges one BusReading: a row for the bus, and one for each board it expects or reports.
/**
 * Used by CanSummary, whose example shows the rows. Holds no state.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::BusReading bus;
 * bus.bus = "can1";
 * bus.driver_state = "inactive";
 * bus.manager = "off";
 * const rover_can_bus::supervisor::Judged judged = rover_can_bus::supervisor::BusRows("sup").bus(bus);
 * EXPECT_EQ(judged.row.name, "sup: bus can1");
 * EXPECT_EQ(judged.row.message, "driver inactive; boards unknown, no manager");
 * \endcode
 */
class BusRows
{
public:
  /// `prefix` begins every row name: "<prefix>: bus can0".
  explicit BusRows(std::string prefix);

  /// The row of the bus: driver, manager, bus state and the collectors' findings.
  Judged bus(const BusReading & bus) const;

  /// One row per board: those the bus expects, then any other the manager reports.
  std::vector<Judged> boards(const BusReading & bus) const;

  /// A row named "<prefix>: <kind>".
  Row row(
    const std::string & kind, Level level, const std::string & message, Values values,
    const std::string & hardware_id = "") const;

private:
  static std::vector<Finding> driver(const BusReading & bus);
  static std::vector<Finding> manager(const BusReading & bus);
  static std::vector<Finding> health(const BusReading & bus);
  Judged board(
    const BusReading & bus, const std::string & name,
    const BoardReading * reading) const;
  static std::optional<std::string> board_phrase(const BoardReading & reading, Level level);

  std::string prefix_;
};

}  // namespace rover_can_bus::supervisor
