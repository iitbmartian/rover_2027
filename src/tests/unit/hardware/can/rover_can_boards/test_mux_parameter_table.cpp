// MuxParameterTable: which parameters of a command mux act at once, and what each refuses.
#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "rover_can_boards/mux/mux_parameter_table.hpp"

namespace
{

using rclcpp::ParameterValue;
using rover_can_boards::MuxParameterTable;
using rover_can_bus::ParameterEntry;
using rover_can_bus::ParameterKind;

// Every parameter of a <board>_command_mux file of rover_configs.
const std::vector<std::string> kNames = {
  "board", "controls_topic", "bench_topic", "source_topic", "command_topic", "command_depth",
  "safety_brake_topic", "bench_hold", "check_period", "restart_delay"};

std::map<std::string, ParameterEntry> table()
{
  std::map<std::string, ParameterEntry> found;
  for (const ParameterEntry & entry : MuxParameterTable::build(kNames)) {
    found[entry.name] = entry;
  }
  return found;
}

std::string refusal(const std::string & name, const ParameterValue & value)
{
  return table().at(name).check(value);
}

TEST(MuxParameterTable, OnlyTheTimesAreLive)
{
  for (const auto & [name, entry] : table()) {
    const bool time = name == "bench_hold" || name == "check_period" || name == "restart_delay";
    EXPECT_EQ(entry.kind, time ? ParameterKind::kLive : ParameterKind::kRestart) << name;
  }
  EXPECT_EQ(table().size(), kNames.size());
}

TEST(MuxParameterTable, ATimeOutOfItsRangeIsRefused)
{
  EXPECT_EQ(refusal("bench_hold", ParameterValue(0.5)), "");
  EXPECT_EQ(refusal("bench_hold", ParameterValue(0.1)), "");
  EXPECT_EQ(refusal("bench_hold", ParameterValue(10.0)), "");
  for (const double wrong : {0.0, -1.0, 0.09, 10.1, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    EXPECT_NE(refusal("bench_hold", ParameterValue(wrong)), "") << wrong;
  }
  EXPECT_NE(refusal("check_period", ParameterValue(0.0)), "");
  EXPECT_NE(refusal("restart_delay", ParameterValue(0.0)), "");
  EXPECT_NE(refusal("bench_hold", ParameterValue(std::string("long"))), "");
}

TEST(MuxParameterTable, AWrongNameOrDepthIsRefused)
{
  EXPECT_EQ(refusal("bench_topic", ParameterValue(std::string("hw/fr/bench_command"))), "");
  EXPECT_NE(refusal("bench_topic", ParameterValue(std::string(""))), "");
  EXPECT_NE(refusal("controls_topic", ParameterValue(std::string("hw//command"))), "");
  EXPECT_NE(refusal("board", ParameterValue(std::string(""))), "");
  EXPECT_NE(refusal("command_depth", ParameterValue(int64_t{0})), "");
}

TEST(MuxParameterTable, ANameWithoutARowIsRefused)
{
  EXPECT_THROW(MuxParameterTable::build({"bench_hold", "brake_topic"}), std::invalid_argument);
}

}  // namespace
