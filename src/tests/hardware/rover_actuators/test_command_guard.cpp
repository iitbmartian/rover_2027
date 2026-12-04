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

TEST(Guard, NoEstopMessageForEstopTimeoutCountsAsAnEstop)
{
  GuardConfig config;
  config.estop_timeout = 1.0;
  CommandGuard guard(config, 10.0);
  EXPECT_FALSE(guard.stopped(10.9));
  EXPECT_TRUE(guard.stopped(11.1));  // none heard since the start
  EXPECT_EQ(guard.check(false, 11.2), Verdict::kStop);
  guard.estop(false, 11.5);  // a released e-stop that is heard again
  EXPECT_FALSE(guard.stopped(12.4));
  EXPECT_EQ(guard.check(false, 12.4), Verdict::kSend);
  EXPECT_TRUE(guard.stopped(12.6));  // and silent again
}

TEST(Guard, EstopTimeoutZeroIsOff)
{
  CommandGuard guard({}, 0.0);
  EXPECT_FALSE(guard.stopped(1e6));
  GuardConfig config;
  config.obey_estop = false;
  config.estop_timeout = 1.0;
  EXPECT_FALSE(CommandGuard(config, 0.0).stopped(100.0));
}
