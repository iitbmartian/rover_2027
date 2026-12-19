// RunSchedule: a run starts only inside the limits of its form, sends its values until its time is
// up or it is stopped, then sends zero_frames zeros and goes quiet.
#include <gtest/gtest.h>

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

TEST(RunSchedule, ARunOverTheLimitIsRefusedWithTheLimit)
{
  auto runs = schedule();
  EXPECT_EQ(
    runs.start("shoulder", {{"input_velocity", 0.7}}, 1.0, 0.0),
    "input_velocity is at most 0.5 turn/s either way");
  EXPECT_FALSE(runs.running("shoulder"));
}

TEST(RunSchedule, ARunLongerThanTheShortestMovingBoxAllowsIsRefused)
{
  auto runs = schedule();
  EXPECT_EQ(
    runs.start("fr", {{"motor1", 0.2}, {"motor2", 0.2}}, 6.0, 0.0),
    "a run of motor1 lasts at most 5 s");
  // motor1 at zero does not move, so only motor2's 600 s count
  EXPECT_EQ(runs.start("fr", {{"motor1", 0.0}, {"motor2", 0.2}}, 6.0, 0.0), "");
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

// fr with another limit of motor1.
rover_bench::BoardForm limited(double max)
{
  auto p = rover_bench_test::stm32_parameters();
  p.numbers_["fr.motor1.max"] = max;
  return rover_bench::BoardForm::from_parameters("fr", p);
}

TEST(RunSchedule, ALoweredLimitEndsTheRunBeyondItWithZeros)
{
  auto runs = schedule();
  runs.start("fr", {{"motor1", 0.6}}, 2.0, 0.0);
  runs.start("shoulder", {{"input_velocity", 0.2}}, 1.0, 0.0);
  EXPECT_EQ(runs.set_forms({limited(0.5)}), (std::vector<std::string>{"fr"}));
  EXPECT_FALSE(runs.running("fr"));
  EXPECT_TRUE(runs.running("shoulder"));
  EXPECT_EQ(runs.tick(0.1).at("fr").at("motor1"), 0.0);
  EXPECT_EQ(
    runs.start("fr", {{"motor1", 0.6}}, 1.0, 0.2), "motor1 is at most 0.5 duty either way");
}

TEST(RunSchedule, ARunWithinTheNewLimitGoesOn)
{
  auto runs = schedule();
  runs.start("fr", {{"motor1", -0.5}}, 2.0, 0.0);
  EXPECT_TRUE(runs.set_forms({limited(0.5)}).empty());  // the limit itself is allowed
  EXPECT_EQ(runs.tick(0.1).at("fr").at("motor1"), -0.5);
  EXPECT_EQ(runs.remaining("fr", 0.5), 1.5);
}

TEST(RunSchedule, ARaisedLimitLetsTheNextRunPass)
{
  auto runs = schedule();
  runs.set_forms({limited(2.0)});
  EXPECT_EQ(runs.start("fr", {{"motor1", 1.5}}, 1.0, 0.0), "");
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
