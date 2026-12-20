// BenchParameterTable: which parameters of the bench node act at once, and what each refuses.
#include <gtest/gtest.h>

#include <cstdint>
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
  "tick_period", "mux_hold", "restart_delay", "zero_frames", "odrive.closed_loop_state",
  "odrive.velocity_mode", "odrive.passthrough_input", "odrive.mode_resend_period",
  "odrive.start_retry_period", "odrive.status_timeout"};
const std::vector<std::string> kRestart = {
  "run_action", "stop_all_service", "safety_brake_topic", "command_depth", "boards", "fr.message",
  "fr.boxes", "fr.command_topic", "fr.source_topic", "fr.mux_node", "fr.state_topic"};

// The refusal of `value` for `name`.
std::string refusal(const std::string & name, const ParameterValue & value)
{
  const auto entries = BenchParameterTable::build({name});
  return entries.at(0).check(value);
}

TEST(BenchParameterTable, TheNumbersAreLiveAndTheNamesRestart)
{
  for (const ParameterEntry & entry : BenchParameterTable::build(kLive)) {
    EXPECT_EQ(entry.kind, ParameterKind::kLive) << entry.name;
  }
  for (const ParameterEntry & entry : BenchParameterTable::build(kRestart)) {
    EXPECT_EQ(entry.kind, ParameterKind::kRestart) << entry.name;
  }
}

TEST(BenchParameterTable, ATickLongerThanAMuxHoldsIsRefused)
{
  EXPECT_EQ(refusal("tick_period", ParameterValue(0.02)), "");
  EXPECT_NE(refusal("tick_period", ParameterValue(0.1)), "");
  EXPECT_NE(refusal("tick_period", ParameterValue(0.0)), "");
}

TEST(BenchParameterTable, WrongTimesNamesAndListsAreRefused)
{
  EXPECT_NE(refusal("zero_frames", ParameterValue(int64_t{0})), "");
  EXPECT_EQ(refusal("mux_hold", ParameterValue(0.5)), "");
  EXPECT_NE(refusal("mux_hold", ParameterValue(0.0)), "");
  EXPECT_NE(refusal("fr.message", ParameterValue(std::string("can"))), "");
  EXPECT_EQ(refusal("fr.message", ParameterValue(std::string("stm32_servo"))), "");
  EXPECT_NE(refusal("fr.boxes", ParameterValue(std::vector<std::string>{"motor3"})), "");
  EXPECT_EQ(
    refusal("gripper.boxes", ParameterValue(std::vector<std::string>{"motor1", "servo"})), "");
  EXPECT_NE(refusal("fr.command_topic", ParameterValue(std::string("hw//x"))), "");
  EXPECT_NE(refusal("odrive.closed_loop_state", ParameterValue(int64_t{-1})), "");
}

TEST(BenchParameterTable, NoRowLimitsADutyOrATime)
{
  for (const char * name :
    {"fr.seconds", "fr.motor1.max", "fr.motor1.default", "fr.motor1.max_seconds"})
  {
    EXPECT_THROW(BenchParameterTable::build({name}), std::invalid_argument) << name;
  }
}

TEST(BenchParameterTable, ANameWithoutARowIsRefused)
{
  for (const char * name : {"speed", "fr.colour", "fr.motor1.colour"}) {
    EXPECT_THROW(BenchParameterTable::build({name}), std::invalid_argument) << name;
  }
}

}  // namespace
