// What an arm command may do: the e-stop, and what follows it.
#include <gtest/gtest.h>

#include <optional>

#include "rover_actuators/shared/command_guard.hpp"

using rover_actuators::CommandGuard;
using rover_actuators::GuardConfig;
using rover_actuators::Verdict;

TEST(Guard, CommandsPassWithoutAnEstop)
{
  CommandGuard guard({}, 0.0);
  guard.check(true, std::nullopt, 0.5);  // the first command after the start: a zero
  EXPECT_EQ(guard.check(false, std::nullopt, 1.0), Verdict::kSend);
  EXPECT_EQ(guard.check(true, std::nullopt, 1.1), Verdict::kSend);
}

TEST(Guard, AnEstopTurnsEveryCommandIntoAStopUntilItIsReleased)
{
  CommandGuard guard({}, 0.0);
  guard.estop(true, 1.0);
  EXPECT_TRUE(guard.stopped(1.0));
  EXPECT_EQ(guard.check(false, std::nullopt, 1.1), Verdict::kStop);
  EXPECT_EQ(guard.check(true, std::nullopt, 1.2), Verdict::kStop);
  guard.estop(false, 2.0);
  EXPECT_FALSE(guard.stopped(2.0));
  EXPECT_EQ(guard.check(true, std::nullopt, 2.1), Verdict::kSend);  // a zero is the first after it
  EXPECT_EQ(guard.check(false, std::nullopt, 2.2), Verdict::kSend);
}

TEST(Guard, ObeyEstopFalseNeverStops)
{
  GuardConfig config;
  config.obey_estop = false;
  CommandGuard guard(config, 0.0);
  guard.estop(true, 1.0);
  EXPECT_FALSE(guard.stopped(1.0));
  guard.check(true, std::nullopt, 1.05);
  EXPECT_EQ(guard.check(false, std::nullopt, 1.1), Verdict::kSend);
}

TEST(Guard, NoEstopMessageForEstopTimeoutCountsAsAnEstop)
{
  GuardConfig config;
  config.estop_timeout = 1.0;
  CommandGuard guard(config, 10.0);
  EXPECT_FALSE(guard.stopped(10.9));
  EXPECT_TRUE(guard.stopped(11.1));  // none heard since the start
  EXPECT_EQ(guard.check(false, std::nullopt, 11.2), Verdict::kStop);
  guard.estop(false, 11.5);  // a released e-stop that is heard again
  EXPECT_FALSE(guard.stopped(12.4));
  EXPECT_EQ(guard.check(true, std::nullopt, 12.3), Verdict::kSend);  // a zero first
  EXPECT_EQ(guard.check(false, std::nullopt, 12.4), Verdict::kSend);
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

TEST(Guard, AfterTheStartMotionNeedsAZeroCommandOrAPause)
{
  CommandGuard guard({}, 0.0);
  // held down while this started
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.2), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(true, std::nullopt, 0.3), Verdict::kSend);  // a zero is always obeyed
  EXPECT_EQ(guard.check(false, std::nullopt, 0.4), Verdict::kSend);

  CommandGuard paused({}, 0.0);
  EXPECT_EQ(paused.check(false, std::nullopt, 0.1), Verdict::kWaitZero);
  // 0.6 s of silence, more than pause_as_zero
  EXPECT_EQ(paused.check(false, std::nullopt, 0.7), Verdict::kSend);
}

TEST(Guard, ThePauseIsAGapBetweenTwoCommandsNotTimeSinceTheStart)
{
  CommandGuard guard({}, 0.0);
  // a held stream that was already running when this node started, first command 4 s later
  EXPECT_EQ(guard.check(false, std::nullopt, 4.0), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 4.05), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 4.1), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 4.7), Verdict::kSend);  // 0.6 s between two commands

  CommandGuard lost({}, 0.0);
  lost.check(true, std::nullopt, 0.0);
  lost.need_zero();  // the time since the last command does not release the first one after it
  EXPECT_EQ(lost.check(false, std::nullopt, 5.0), Verdict::kWaitZero);
  EXPECT_EQ(lost.check(false, std::nullopt, 5.1), Verdict::kWaitZero);

  CommandGuard stopped({}, 0.0);
  stopped.check(true, std::nullopt, 0.0);
  stopped.estop(true, 1.0);
  stopped.estop(false, 2.0);
  EXPECT_EQ(stopped.check(false, std::nullopt, 9.0), Verdict::kWaitZero);
  EXPECT_EQ(stopped.check(false, std::nullopt, 9.1), Verdict::kWaitZero);
}

TEST(Guard, PauseAsZeroZeroIsOffSoOnlyAZeroCommandEndsTheWait)
{
  GuardConfig config;
  config.pause_as_zero = 0.0;
  CommandGuard guard(config, 0.0);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 60.0), Verdict::kWaitZero);  // a minute of silence
  EXPECT_EQ(guard.check(false, std::nullopt, 600.0), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(true, std::nullopt, 600.1), Verdict::kSend);
  EXPECT_EQ(guard.check(false, std::nullopt, 600.2), Verdict::kSend);

  guard.estop(true, 601.0);  // a held command through an e-stop and a long quiet release
  EXPECT_EQ(guard.check(false, std::nullopt, 601.1), Verdict::kStop);
  guard.estop(false, 602.0);
  EXPECT_EQ(guard.check(false, std::nullopt, 700.0), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 800.0), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(true, std::nullopt, 800.1), Verdict::kSend);
  EXPECT_EQ(guard.check(false, std::nullopt, 800.2), Verdict::kSend);
}

TEST(Guard, AfterAnEstopMotionNeedsAZeroCommandOrAPause)
{
  CommandGuard guard({}, 0.0);
  guard.check(true, std::nullopt, 0.0);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kSend);
  guard.estop(true, 1.0);
  // the command is held down meanwhile
  EXPECT_EQ(guard.check(false, std::nullopt, 1.1), Verdict::kStop);
  EXPECT_EQ(guard.check(false, std::nullopt, 1.5), Verdict::kStop);
  EXPECT_EQ(guard.check(false, std::nullopt, 1.9), Verdict::kStop);
  guard.estop(false, 2.0);
  EXPECT_EQ(guard.check(false, std::nullopt, 2.1), Verdict::kWaitZero);  // still held down
  EXPECT_EQ(guard.check(false, std::nullopt, 2.2), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(true, std::nullopt, 2.3), Verdict::kSend);
  EXPECT_EQ(guard.check(false, std::nullopt, 2.4), Verdict::kSend);
}

TEST(Guard, AnEstopWithoutCommandsStillWaitsForAZeroAfterIt)
{
  CommandGuard guard({}, 0.0);
  guard.check(true, std::nullopt, 0.0);
  guard.estop(true, 0.1);
  guard.estop(false, 0.2);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.3), Verdict::kWaitZero);
}

TEST(Guard, ALostBoardNeedsAZeroToo)
{
  CommandGuard guard({}, 0.0);
  guard.check(true, std::nullopt, 0.0);
  guard.need_zero();
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kWaitZero);
}

TEST(Guard, RequireZeroAfterStopFalseSendsAtOnce)
{
  GuardConfig config;
  config.require_zero_after_stop = false;
  CommandGuard guard(config, 0.0);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kSend);
  guard.estop(true, 1.0);
  guard.estop(false, 2.0);
  EXPECT_EQ(guard.check(false, std::nullopt, 2.1), Verdict::kSend);
}

TEST(Guard, ACommandOlderThanMaxCommandAgeIsRefusedButAStopIsNot)
{
  CommandGuard guard({}, 0.0);
  guard.check(true, std::nullopt, 0.0);
  EXPECT_EQ(guard.check(false, 0.4, 1.0), Verdict::kSend);
  EXPECT_EQ(guard.check(false, 0.6, 1.1), Verdict::kStale);
  EXPECT_EQ(guard.check(false, std::nullopt, 1.2), Verdict::kSend);  // no stamp: accepted
  EXPECT_EQ(guard.check(false, -3.0, 1.3), Verdict::kSend);  // a stamp ahead of the clock too
  EXPECT_EQ(guard.check(true, 99.0, 1.4), Verdict::kSend);  // stop commands are always obeyed
}

TEST(Guard, AnOldCommandDoesNotEndTheWaitForAZero)
{
  CommandGuard guard({}, 0.0);
  EXPECT_EQ(guard.check(false, 5.0, 0.1), Verdict::kStale);  // a replay after a long stall
  EXPECT_EQ(guard.check(false, 0.0, 0.2), Verdict::kWaitZero);  // the first fresh one still waits
}

TEST(Guard, MaxCommandAgeZeroIsOff)
{
  GuardConfig config;
  config.max_command_age = 0.0;
  CommandGuard guard(config, 0.0);
  guard.check(true, std::nullopt, 0.0);
  EXPECT_EQ(guard.check(false, 100.0, 1.0), Verdict::kSend);
}
