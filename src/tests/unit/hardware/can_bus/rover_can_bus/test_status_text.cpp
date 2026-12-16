// StatusText: the rows as lines, limited to boards or a bus, with the overall row always kept.
#include <gtest/gtest.h>

#include <set>
#include <string>
#include <vector>

#include "fakes/supervisor_readings.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"
#include "rover_can_bus/can_supervisor/status/can_summary.hpp"
#include "rover_can_bus/can_supervisor/status/status_text.hpp"

namespace
{

using rover_can_bus::supervisor::CanSummary;
using rover_can_bus::supervisor::Row;
using rover_can_bus::supervisor::StatusText;

const char kPrefix[] = "can_supervisor";

std::vector<Row> rows()
{
  const std::vector<rover_can_bus::supervisor::BusReading> buses{
    fakes::bus("can0", {"fr", "fl"}), fakes::bus("can1", {"wrist"})};
  return CanSummary(kPrefix).rows(buses, std::nullopt, "");
}

// The row names of the lines: "ok     board fr: healthy" gives "board fr".
std::vector<std::string> names(const std::vector<std::string> & lines)
{
  std::vector<std::string> found;
  for (const std::string & line : lines) {
    const std::string name = line.substr(0, line.find(": "));
    found.push_back(rover_can_bus::supervisor::trimmed(name.substr(name.find(' '))));
  }
  return found;
}

TEST(StatusText, every_row_is_a_line_with_its_level_first)
{
  const auto lines = StatusText::lines(rows(), kPrefix, {}, "");
  const std::vector<std::string> expected{
    "bus can0", "board fr", "board fl", "bus can1", "board wrist", "system", "overall"};
  EXPECT_EQ(names(lines), expected);
  EXPECT_EQ(lines[0].rfind("ok     bus can0: ", 0), 0u);
}

TEST(StatusText, named_boards_give_their_rows_and_the_overall_row_only)
{
  const auto lines = StatusText::lines(rows(), kPrefix, {"fr", "wrist"}, "");
  const std::vector<std::string> expected{"board fr", "board wrist", "overall"};
  EXPECT_EQ(names(lines), expected);
}

TEST(StatusText, a_bus_gives_its_bus_row_its_boards_and_the_overall_row)
{
  const auto lines = StatusText::lines(rows(), kPrefix, std::set<std::string>(), "can1");
  const std::vector<std::string> expected{"bus can1", "board wrist", "overall"};
  EXPECT_EQ(names(lines), expected);
}

}  // namespace
