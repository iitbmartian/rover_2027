// BenchParameterTable: which parameters of the bench node act at once, and what each refuses.
#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "rover_bench/bench/bench_parameter_table.hpp"

namespace
{

using rclcpp::ParameterValue;
using rover_bench::BenchParameterTable;
using rover_can_bus::ParameterEntry;
using rover_can_bus::ParameterKind;

// One of each family of the bench file of rover_configs.
const std::vector<std::string> kLive = {
  "tick_period", "restart_delay", "zero_frames", "odrive.closed_loop_state",
  "odrive.velocity_mode", "odrive.passthrough_input", "odrive.mode_resend_period",
  "odrive.start_retry_period", "odrive.status_timeout", "fr.seconds", "fr.motor1.unit",
  "fr.motor1.max", "fr.motor1.default", "fr.motor1.max_seconds"};
const std::vector<std::string> kRestart = {
  "run_action", "stop_all_service", "safety_brake_topic", "command_depth", "boards", "fr.message",
  "fr.boxes", "fr.command_topic", "fr.source_topic", "fr.state_topic"};

// The refusal of `value` for `name` while the box has max 1.0 and default 0.2.
std::string refusal(const std::string & name, const ParameterValue & value)
{
  const std::map<std::string, double> now{{"fr.motor1.max", 1.0}, {"fr.motor1.default", 0.2}};
  const auto entries = BenchParameterTable::build(
    {name}, [now](const std::string & asked) {
      const auto found = now.find(asked);
      return found == now.end() ? std::nullopt : std::optional(found->second);
    });
  return entries.at(0).check(value);
}

std::optional<double> nothing(const std::string &) {return std::nullopt;}

TEST(BenchParameterTable, TheLimitsAndTimesAreLiveAndTheNamesRestart)
{
  for (const ParameterEntry & entry : BenchParameterTable::build(kLive, nothing)) {
    EXPECT_EQ(entry.kind, ParameterKind::kLive) << entry.name;
  }
  for (const ParameterEntry & entry : BenchParameterTable::build(kRestart, nothing)) {
    EXPECT_EQ(entry.kind, ParameterKind::kRestart) << entry.name;
  }
}

TEST(BenchParameterTable, ATickLongerThanAMuxHoldsIsRefused)
{
  EXPECT_EQ(refusal("tick_period", ParameterValue(0.02)), "");
  EXPECT_NE(refusal("tick_period", ParameterValue(0.1)), "");
  EXPECT_NE(refusal("tick_period", ParameterValue(0.0)), "");
}

TEST(BenchParameterTable, AMaxIsAboveZeroAndNotBelowTheDefault)
{
  EXPECT_EQ(refusal("fr.motor1.max", ParameterValue(0.5)), "");
  EXPECT_EQ(refusal("fr.motor1.max", ParameterValue(0.2)), "");
  for (const double wrong : {0.1, 0.0, -0.5, std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_NE(refusal("fr.motor1.max", ParameterValue(wrong)), "") << wrong;
  }
  EXPECT_EQ(
    refusal("fr.motor1.max", ParameterValue(0.1)),
    "fr.motor1.default is 0.200000: change it first, the default of a box may not be beyond its "
    "max");
}

TEST(BenchParameterTable, ADefaultStaysWithinTheMaxEitherWay)
{
  EXPECT_EQ(refusal("fr.motor1.default", ParameterValue(-1.0)), "");
  EXPECT_NE(refusal("fr.motor1.default", ParameterValue(1.1)), "");
  EXPECT_NE(refusal("fr.motor1.default", ParameterValue(-1.1)), "");
}

TEST(BenchParameterTable, WrongTimesNamesAndListsAreRefused)
{
  EXPECT_NE(refusal("fr.motor1.max_seconds", ParameterValue(0.0)), "");
  EXPECT_NE(refusal("fr.seconds", ParameterValue(-1.0)), "");
  EXPECT_NE(refusal("zero_frames", ParameterValue(int64_t{0})), "");
  EXPECT_NE(refusal("fr.message", ParameterValue(std::string("can"))), "");
  EXPECT_NE(refusal("fr.boxes", ParameterValue(std::vector<std::string>{"motor3"})), "");
  EXPECT_NE(refusal("fr.command_topic", ParameterValue(std::string("hw//x"))), "");
  EXPECT_NE(refusal("odrive.closed_loop_state", ParameterValue(int64_t{-1})), "");
}

TEST(BenchParameterTable, ANameWithoutARowIsRefused)
{
  for (const char * name : {"speed", "fr.colour", "fr.motor1.colour"}) {
    EXPECT_THROW(BenchParameterTable::build({name}, nothing), std::invalid_argument) << name;
  }
}

}  // namespace
