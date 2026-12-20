// RunSchedule: a run starts unless a value cannot be sent, sends its values until its time is up or
// it is stopped, then sends zero_frames zeros and goes quiet. There is no limit of duty or time.
#include <gtest/gtest.h>

#include <cfloat>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "form_parameters.hpp"
#include "rover_bench/runs/run_schedule.hpp"

namespace
{

using rover_bench::RunSchedule;
using rover_bench::Values;

constexpr int kZeros = 3;

RunSchedule schedule()
{
  return RunSchedule({rover_bench_test::stm32_form(), rover_bench_test::odrive_form()}, kZeros);
}

TEST(RunSchedule, ARunSendsItsValuesAndZeroForTheBoxLeftOut)
{
  auto runs = schedule();
  EXPECT_EQ(runs.start("fr", {{"motor2", -0.4}}, 2.0, 10.0), "");
  EXPECT_TRUE(runs.running("fr"));
  const auto sent = runs.tick(10.02);
  ASSERT_EQ(sent.count("fr"), 1u);
  EXPECT_EQ(sent.at("fr"), (Values{{"motor1", 0.0}, {"motor2", -0.4}}));
  EXPECT_EQ(sent.count("shoulder"), 0u);
}

TEST(RunSchedule, TheRemainingTimeCountsDown)
{
  auto runs = schedule();
  runs.start("fr", {{"motor1", 0.3}}, 2.0, 10.0);
  EXPECT_EQ(runs.remaining("fr", 10.5), 1.5);
  EXPECT_EQ(runs.remaining("fr", 13.0), 0.0);
  EXPECT_EQ(runs.remaining("shoulder", 10.5), 0.0);
}

TEST(RunSchedule, AValueThatCannotBeSentIsRefusedWithTheReason)
{
  auto runs = schedule();
  EXPECT_EQ(runs.start("fr", {{"motor1", 1.5}}, 1.0, 0.0), "motor1 is a duty, -1 to 1");
  EXPECT_EQ(
    runs.start("shoulder", {{"input_velocity", 1e300}}, 1.0, 0.0),
    "input_velocity does not fit the float32 of the frame");
  EXPECT_FALSE(runs.running("fr"));
  EXPECT_FALSE(runs.running("shoulder"));
}

TEST(RunSchedule, ASpeedOfAnySizeThatFitsIsTaken)
{
  auto runs = schedule();
  EXPECT_EQ(runs.start("shoulder", {{"input_velocity", 25.0}}, 1.0, 0.0), "");
  EXPECT_EQ(runs.tick(0.1).at("shoulder").at("input_velocity"), 25.0);
}

TEST(RunSchedule, ADayLongRunIsTaken)
{
  auto runs = schedule();
  EXPECT_EQ(runs.start("fr", {{"motor1", 0.2}, {"motor2", 0.2}}, 86400.0, 0.0), "");
  EXPECT_EQ(runs.tick(80000.0).at("fr").at("motor1"), 0.2);
}

TEST(RunSchedule, AVeryLongTimeDoesNotOverflowAndEndsOnlyWithAStop)
{
  for (const double seconds : {1e300, DBL_MAX}) {
    auto runs = schedule();
    EXPECT_EQ(runs.start("fr", {{"motor1", 0.2}}, seconds, 1000.0), "") << seconds;
    EXPECT_TRUE(runs.running("fr"));
    EXPECT_EQ(runs.tick(1e9).at("fr").at("motor1"), 0.2);
    EXPECT_TRUE(runs.running("fr"));
    EXPECT_GT(runs.remaining("fr", 1e9), 1e9);
    EXPECT_FALSE(std::isnan(runs.remaining("fr", 1e9)));
    runs.stop("fr");
    EXPECT_EQ(runs.tick(1e9).at("fr").at("motor1"), 0.0);
  }
}

TEST(RunSchedule, ATimeThatIsInfiniteIsRefused)
{
  auto runs = schedule();
  EXPECT_EQ(runs.start("fr", {{"motor1", 0.2}}, INFINITY, 0.0), "the time is not a number");
  EXPECT_FALSE(runs.running("fr"));
}

TEST(RunSchedule, AGripperRunNeedsTheServoPositionAndZerosLeaveItOut)
{
  auto runs = RunSchedule({rover_bench_test::servo_form()}, kZeros);
  EXPECT_EQ(
    runs.start("gripper", {{"motor1", 0.2}}, 1.0, 0.0),
    "servo is not given: the board moves it with every command");
  EXPECT_EQ(runs.start("gripper", {{"motor1", 0.2}, {"servo", 0.5}}, 1.0, 0.0), "");
  EXPECT_EQ(runs.tick(0.1).at("gripper"), (Values{{"motor1", 0.2}, {"servo", 0.5}}));
  runs.stop("gripper");
  EXPECT_EQ(runs.tick(0.2).at("gripper"), (Values{{"motor1", 0.0}}));
}

TEST(RunSchedule, ZeroTimeOrATimeThatIsNoNumberIsRefused)
{
  auto runs = schedule();
  EXPECT_EQ(runs.start("fr", {{"motor1", 0.2}}, 0.0, 0.0), "the time must be above 0 s");
  EXPECT_EQ(runs.start("fr", {{"motor1", 0.2}}, -1.0, 0.0), "the time must be above 0 s");
  EXPECT_EQ(runs.start("fr", {{"motor1", 0.2}}, std::nan(""), 0.0), "the time is not a number");
  EXPECT_FALSE(runs.running("fr"));
}

TEST(RunSchedule, AllZeroIsRefused)
{
  auto runs = schedule();
  EXPECT_EQ(
    runs.start("fr", {{"motor1", 0.0}, {"motor2", 0.0}}, 1.0, 0.0),
    "every value is 0: nothing to run");
  EXPECT_EQ(runs.start("fr", {}, 1.0, 0.0), "every value is 0: nothing to run");
}

TEST(RunSchedule, AZeroForABoxTheBoardLacksIsNotGivenButAnyOtherValueIsRefused)
{
  auto runs = schedule();
  const Values typed{{"motor1", 0.2}, {"motor2", 0.0}, {"input_velocity", 0.0}};  // goal defaults
  EXPECT_EQ(runs.given("fr", typed), (Values{{"motor1", 0.2}, {"motor2", 0.0}}));
  EXPECT_EQ(runs.start("fr", runs.given("fr", typed), 2.0, 0.0), "");
  const Values wrong{{"motor1", 0.2}, {"input_velocity", 0.3}};
  EXPECT_EQ(runs.given("fr", wrong), wrong);  // kept, so that start says why
  EXPECT_EQ(
    runs.start("fr", runs.given("fr", wrong), 2.0, 0.0),
    "fr has no input_velocity: it has motor1, motor2");
  EXPECT_EQ(runs.given("drill", typed), typed);
}

TEST(RunSchedule, AnUnknownBoxOrBoardIsRefused)
{
  auto runs = schedule();
  EXPECT_EQ(
    runs.start("fr", {{"input_velocity", 0.2}}, 1.0, 0.0),
    "fr has no input_velocity: it has motor1, motor2");
  EXPECT_EQ(
    runs.start("drill", {{"motor1", 0.2}}, 1.0, 0.0),
    "no board drill: the boards are fr, shoulder");
}

TEST(RunSchedule, TheEndOfTheTimeSendsZerosThenNothing)
{
  auto runs = schedule();
  runs.start("fr", {{"motor1", 0.3}}, 1.0, 0.0);
  EXPECT_EQ(runs.tick(0.5).at("fr").at("motor1"), 0.3);
  for (int i = 0; i < kZeros; ++i) {
    const auto sent = runs.tick(1.0 + 0.02 * i);
    ASSERT_EQ(sent.count("fr"), 1u);
    EXPECT_EQ(sent.at("fr"), (Values{{"motor1", 0.0}, {"motor2", 0.0}}));
    EXPECT_FALSE(runs.running("fr"));
  }
  EXPECT_TRUE(runs.quiet("fr"));
  EXPECT_TRUE(runs.tick(2.0).empty());
}

TEST(RunSchedule, AStopSendsZerosThenNothing)
{
  auto runs = schedule();
  runs.start("fr", {{"motor1", 0.3}}, 2.0, 0.0);
  runs.stop("fr");
  EXPECT_FALSE(runs.running("fr"));
  EXPECT_FALSE(runs.quiet("fr"));
  for (int i = 0; i < kZeros; ++i) {
    EXPECT_EQ(runs.tick(0.1).at("fr").at("motor1"), 0.0);
  }
  EXPECT_TRUE(runs.tick(0.2).empty());
  EXPECT_TRUE(runs.quiet("fr"));
}

TEST(RunSchedule, AStopOfAQuietBoardSendsNothing)
{
  auto runs = schedule();
  runs.stop("fr");
  runs.stop("drill");
  EXPECT_TRUE(runs.tick(0.0).empty());
}

TEST(RunSchedule, TwoBoardsRunAtOnceAndStopAllStopsBoth)
{
  auto runs = schedule();
  runs.start("fr", {{"motor1", 0.3}}, 2.0, 0.0);
  runs.start("shoulder", {{"input_velocity", -0.2}}, 1.0, 0.0);
  auto sent = runs.tick(0.1);
  EXPECT_EQ(sent.size(), 2u);
  EXPECT_EQ(sent.at("shoulder"), (Values{{"input_velocity", -0.2}}));
  runs.stop_all();
  sent = runs.tick(0.2);
  EXPECT_EQ(sent.at("fr").at("motor1"), 0.0);
  EXPECT_EQ(sent.at("shoulder").at("input_velocity"), 0.0);
  EXPECT_FALSE(runs.running("fr"));
  EXPECT_FALSE(runs.running("shoulder"));
}

TEST(RunSchedule, ANewRunDuringTheZerosStartsAtOnce)
{
  auto runs = schedule();
  runs.start("fr", {{"motor1", 0.3}}, 1.0, 0.0);
  runs.stop("fr");
  runs.tick(0.1);
  EXPECT_EQ(runs.start("fr", {{"motor1", -0.3}}, 1.0, 0.2), "");
  EXPECT_EQ(runs.tick(0.3).at("fr").at("motor1"), -0.3);
}

TEST(RunSchedule, ARefusedRunLeavesTheRunningOneAlone)
{
  auto runs = schedule();
  runs.start("fr", {{"motor1", 0.3}}, 2.0, 0.0);
  EXPECT_NE(runs.start("fr", {{"motor1", 3.0}}, 1.0, 0.1), "");
  EXPECT_EQ(runs.tick(0.2).at("fr").at("motor1"), 0.3);
}

TEST(RunSchedule, AnotherNumberOfZerosCountsFromTheNextStop)
{
  auto runs = schedule();
  EXPECT_TRUE(runs.quiet());
  runs.start("fr", {{"motor1", 0.3}}, 2.0, 0.0);
  EXPECT_FALSE(runs.quiet());
  runs.set_zero_frames(1);
  runs.stop("fr");
  EXPECT_FALSE(runs.quiet());  // its zero is still to send
  EXPECT_EQ(runs.tick(0.1).size(), 1u);
  EXPECT_TRUE(runs.tick(0.2).empty());
  EXPECT_TRUE(runs.quiet());
}

TEST(RunSchedule, LessThanOneZeroIsRefused)
{
  auto runs = schedule();
  EXPECT_THROW(runs.set_zero_frames(0), std::invalid_argument);
  EXPECT_THROW(RunSchedule({rover_bench_test::stm32_form()}, -1), std::invalid_argument);
}

}  // namespace
