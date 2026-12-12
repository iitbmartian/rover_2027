// What an arm command may do: the brake, and what follows it.
#include <gtest/gtest.h>

#include <optional>

#include "rover_actuators/shared/command_guard.hpp"

using rover_actuators::CommandGuard;
using rover_actuators::GuardConfig;
using rover_actuators::Verdict;

TEST(Guard, CommandsPassWithoutABrake)
{
  CommandGuard guard;
  guard.check(true, std::nullopt, 0.5);  // the first command after the start: a zero
  EXPECT_EQ(guard.check(false, std::nullopt, 1.0), Verdict::kSend);
  EXPECT_EQ(guard.check(true, std::nullopt, 1.1), Verdict::kSend);
}

TEST(Guard, ABrakeTurnsEveryCommandIntoAStopUntilItIsReleased)
{
  CommandGuard guard;
  guard.brake(true);
  EXPECT_TRUE(guard.stopped());
  EXPECT_EQ(guard.check(false, std::nullopt, 1.1), Verdict::kStop);
  EXPECT_EQ(guard.check(true, std::nullopt, 1.2), Verdict::kStop);
  guard.brake(false);
  EXPECT_FALSE(guard.stopped());
  EXPECT_EQ(guard.check(true, std::nullopt, 2.1), Verdict::kSend);  // a zero is the first after it
  EXPECT_EQ(guard.check(false, std::nullopt, 2.2), Verdict::kSend);
}

TEST(Guard, ObeyBrakeFalseNeverStops)
{
  GuardConfig config;
  config.obey_brake = false;
  CommandGuard guard(config);
  guard.brake(true);
  EXPECT_FALSE(guard.stopped());
  guard.check(true, std::nullopt, 1.05);
  EXPECT_EQ(guard.check(false, std::nullopt, 1.1), Verdict::kSend);
}

TEST(Guard, NoBrakeMessageAtAllNeverStops)
{
  CommandGuard guard;
  EXPECT_FALSE(guard.stopped());  // only a person engages the brake, silence does not
  EXPECT_EQ(guard.check(true, std::nullopt, 0.1), Verdict::kSend);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.2), Verdict::kSend);
  EXPECT_FALSE(guard.stopped());  // still nothing heard, an hour later
  EXPECT_EQ(guard.check(true, std::nullopt, 3600.0), Verdict::kSend);
  EXPECT_EQ(guard.check(false, std::nullopt, 3600.1), Verdict::kSend);
}

TEST(Guard, AfterTheStartMotionNeedsAZeroCommandOrAPause)
{
  CommandGuard guard;
  // held down while this started
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.2), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(true, std::nullopt, 0.3), Verdict::kSend);  // a zero is always obeyed
  EXPECT_EQ(guard.check(false, std::nullopt, 0.4), Verdict::kSend);

  CommandGuard paused;
  EXPECT_EQ(paused.check(false, std::nullopt, 0.1), Verdict::kWaitZero);
  // 0.6 s of silence, more than pause_as_zero
  EXPECT_EQ(paused.check(false, std::nullopt, 0.7), Verdict::kSend);
}

TEST(Guard, ThePauseIsAGapBetweenTwoCommandsNotTimeSinceTheStart)
{
  CommandGuard guard;
  // a held stream that was already running when this node started, first command 4 s later
  EXPECT_EQ(guard.check(false, std::nullopt, 4.0), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 4.05), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 4.1), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 4.7), Verdict::kSend);  // 0.6 s between two commands

  CommandGuard lost;
  lost.check(true, std::nullopt, 0.0);
  lost.need_zero();  // the time since the last command does not release the first one after it
  EXPECT_EQ(lost.check(false, std::nullopt, 5.0), Verdict::kWaitZero);
  EXPECT_EQ(lost.check(false, std::nullopt, 5.1), Verdict::kWaitZero);

  CommandGuard stopped;
  stopped.check(true, std::nullopt, 0.0);
  stopped.brake(true);
  stopped.brake(false);
  EXPECT_EQ(stopped.check(false, std::nullopt, 9.0), Verdict::kWaitZero);
  EXPECT_EQ(stopped.check(false, std::nullopt, 9.1), Verdict::kWaitZero);
}

TEST(Guard, PauseAsZeroZeroIsOffSoOnlyAZeroCommandEndsTheWait)
{
  GuardConfig config;
  config.pause_as_zero = 0.0;
  CommandGuard guard(config);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 60.0), Verdict::kWaitZero);  // a minute of silence
  EXPECT_EQ(guard.check(false, std::nullopt, 600.0), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(true, std::nullopt, 600.1), Verdict::kSend);
  EXPECT_EQ(guard.check(false, std::nullopt, 600.2), Verdict::kSend);

  guard.brake(true);  // a held command through a brake and a long quiet release
  EXPECT_EQ(guard.check(false, std::nullopt, 601.1), Verdict::kStop);
  guard.brake(false);
  EXPECT_EQ(guard.check(false, std::nullopt, 700.0), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(false, std::nullopt, 800.0), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(true, std::nullopt, 800.1), Verdict::kSend);
  EXPECT_EQ(guard.check(false, std::nullopt, 800.2), Verdict::kSend);
}

TEST(Guard, AfterABrakeMotionNeedsAZeroCommandOrAPause)
{
  CommandGuard guard;
  guard.check(true, std::nullopt, 0.0);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kSend);
  guard.brake(true);
  // the command is held down meanwhile
  EXPECT_EQ(guard.check(false, std::nullopt, 1.1), Verdict::kStop);
  EXPECT_EQ(guard.check(false, std::nullopt, 1.5), Verdict::kStop);
  EXPECT_EQ(guard.check(false, std::nullopt, 1.9), Verdict::kStop);
  guard.brake(false);
  EXPECT_EQ(guard.check(false, std::nullopt, 2.1), Verdict::kWaitZero);  // still held down
  EXPECT_EQ(guard.check(false, std::nullopt, 2.2), Verdict::kWaitZero);
  EXPECT_EQ(guard.check(true, std::nullopt, 2.3), Verdict::kSend);
  EXPECT_EQ(guard.check(false, std::nullopt, 2.4), Verdict::kSend);
}

TEST(Guard, ABrakeWithoutCommandsStillWaitsForAZeroAfterIt)
{
  CommandGuard guard;
  guard.check(true, std::nullopt, 0.0);
  guard.brake(true);
  guard.brake(false);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.3), Verdict::kWaitZero);
}

TEST(Guard, ALostBoardNeedsAZeroToo)
{
  CommandGuard guard;
  guard.check(true, std::nullopt, 0.0);
  guard.need_zero();
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kWaitZero);
}

TEST(Guard, RequireZeroAfterStopFalseSendsAtOnce)
{
  GuardConfig config;
  config.require_zero_after_stop = false;
  CommandGuard guard(config);
  EXPECT_EQ(guard.check(false, std::nullopt, 0.1), Verdict::kSend);
  guard.brake(true);
  guard.brake(false);
  EXPECT_EQ(guard.check(false, std::nullopt, 2.1), Verdict::kSend);
}

TEST(Guard, ACommandOlderThanMaxCommandAgeIsRefusedButAStopIsNot)
{
  CommandGuard guard;
  guard.check(true, std::nullopt, 0.0);
  EXPECT_EQ(guard.check(false, 0.4, 1.0), Verdict::kSend);
  EXPECT_EQ(guard.check(false, 0.6, 1.1), Verdict::kStale);
  EXPECT_EQ(guard.check(false, std::nullopt, 1.2), Verdict::kSend);  // no stamp: accepted
  EXPECT_EQ(guard.check(false, -3.0, 1.3), Verdict::kSend);  // a stamp ahead of the clock too
  EXPECT_EQ(guard.check(true, 99.0, 1.4), Verdict::kSend);  // stop commands are always obeyed
}

TEST(Guard, AnOldCommandDoesNotEndTheWaitForAZero)
{
  CommandGuard guard;
  EXPECT_EQ(guard.check(false, 5.0, 0.1), Verdict::kStale);  // a replay after a long stall
  EXPECT_EQ(guard.check(false, 0.0, 0.2), Verdict::kWaitZero);  // the first fresh one still waits
}

TEST(Guard, MaxCommandAgeZeroIsOff)
{
  GuardConfig config;
  config.max_command_age = 0.0;
  CommandGuard guard(config);
  guard.check(true, std::nullopt, 0.0);
  EXPECT_EQ(guard.check(false, 100.0, 1.0), Verdict::kSend);
}
