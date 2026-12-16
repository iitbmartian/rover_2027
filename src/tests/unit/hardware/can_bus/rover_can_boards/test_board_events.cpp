// BoardEvents: the heartbeat verdict, the brake and the refusals in a ring that keeps the newest.
#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "rover_can_boards/debug/board_events.hpp"

namespace
{

using rover_can_boards::BoardEvents;

TEST(BoardEvents, ASecondVerdictThatChangesNothingAddsNoEvent)
{
  BoardEvents events(10);
  events.heartbeat(false, "no heartbeat reply yet", 1);
  events.heartbeat(false, "no heartbeat reply yet", 2);
  const auto recent = events.recent();
  ASSERT_EQ(recent.size(), 1u);
  EXPECT_EQ(recent[0].text, "heartbeat not ready: no heartbeat reply yet");
}

TEST(BoardEvents, AChangeOfVerdictOrOfReasonIsAnEvent)
{
  BoardEvents events(10);
  events.heartbeat(false, "no heartbeat reply yet", 1);
  events.heartbeat(true, "", 2);
  events.heartbeat(false, "restarted", 3);
  const auto recent = events.recent();
  ASSERT_EQ(recent.size(), 3u);
  EXPECT_EQ(recent[1].text, "heartbeat ready");
  EXPECT_EQ(recent[2].text, "heartbeat not ready: restarted");
}

TEST(BoardEvents, TheBrakeIsToldOnlyWhenItChanges)
{
  BoardEvents events(10);
  events.brake(false, 1);
  events.brake(true, 2);
  events.brake(true, 3);
  events.brake(false, 4);
  const auto recent = events.recent();
  ASSERT_EQ(recent.size(), 2u);
  EXPECT_EQ(recent[0].text, "brake engaged");
  EXPECT_EQ(recent[1].text, "brake released");
}

TEST(BoardEvents, ARefusalThatRepeatsCountsUp)
{
  BoardEvents events(10);
  events.refusal("tx", "motor1.duty does not fit", 1);
  events.refusal("tx", "motor1.duty does not fit", 2);
  events.refusal("rx", "too short", 3);
  const auto recent = events.recent();
  ASSERT_EQ(recent.size(), 2u);
  EXPECT_EQ(recent[0].text, "tx refused: motor1.duty does not fit");
  EXPECT_EQ(recent[0].times, 2u);
  EXPECT_EQ(recent[1].text, "rx refused: too short");
}

TEST(BoardEvents, TheRingKeepsTheNewestAndShrinksWithItsCapacity)
{
  BoardEvents events(2);
  events.brake(true, 1);
  events.brake(false, 2);
  events.brake(true, 3);
  auto recent = events.recent();
  ASSERT_EQ(recent.size(), 2u);
  EXPECT_EQ(recent[0].text, "brake released");
  events.set_capacity(1);
  recent = events.recent();
  ASSERT_EQ(recent.size(), 1u);
  EXPECT_EQ(recent[0].text, "brake engaged");
}

TEST(BoardEvents, ARestartAndTheEndOfTheZeroWaitAreEvents)
{
  BoardEvents events(10);
  events.restarted("stopped, rebuilt", 1);
  events.commands_resumed(2);
  const auto recent = events.recent();
  ASSERT_EQ(recent.size(), 2u);
  EXPECT_EQ(recent[0].text, "restart: stopped, rebuilt");
  EXPECT_EQ(recent[1].text, "zero command received, commands pass again");
}

}  // namespace
