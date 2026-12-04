// What an arm command may do: the e-stop, and what follows it.
#include <gtest/gtest.h>

#include "rover_actuators/command_guard.hpp"

using rover_actuators::CommandGuard;
using rover_actuators::GuardConfig;
using rover_actuators::Verdict;

TEST(Guard, CommandsPassWithoutAnEstop)
{
  CommandGuard guard({}, 0.0);
  EXPECT_EQ(guard.check(false, 1.0), Verdict::kSend);
  EXPECT_EQ(guard.check(true, 1.1), Verdict::kSend);
}

TEST(Guard, AnEstopTurnsEveryCommandIntoAStopUntilItIsReleased)
{
  CommandGuard guard({}, 0.0);
  guard.estop(true, 1.0);
  EXPECT_TRUE(guard.stopped(1.0));
  EXPECT_EQ(guard.check(false, 1.1), Verdict::kStop);
  EXPECT_EQ(guard.check(true, 1.2), Verdict::kStop);
  guard.estop(false, 2.0);
  EXPECT_FALSE(guard.stopped(2.0));
  EXPECT_EQ(guard.check(false, 2.1), Verdict::kSend);
}

TEST(Guard, ObeyEstopFalseNeverStops)
{
  GuardConfig config;
  config.obey_estop = false;
  CommandGuard guard(config, 0.0);
  guard.estop(true, 1.0);
  EXPECT_FALSE(guard.stopped(1.0));
  EXPECT_EQ(guard.check(false, 1.1), Verdict::kSend);
}
