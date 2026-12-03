#include "gtest/gtest.h"
#include "rover_can/codec/heartbeat_logic.hpp"

using namespace rover_can::codec;  // NOLINT

TEST(Heartbeat, SilentWrongAndRight)
{
  using State = Heartbeat::State;
  Heartbeat beat;
  beat.start(10.0, 0.5);
  EXPECT_EQ(beat.state(10.4), State::kOk);  // not yet
  EXPECT_EQ(beat.state(10.6), State::kSilent);
  beat.sent(100);
  beat.reply(100, 11.0);
  EXPECT_EQ(beat.state(11.1), State::kOk);
  beat.sent(200);
  beat.reply(100, 11.2);  // late by one: right
  EXPECT_EQ(beat.state(11.3), State::kOk);
  beat.sent(300);
  beat.reply(100, 11.4);  // late by two
  EXPECT_EQ(beat.state(11.4), State::kWrong);
  beat.reply(300, 11.5);
  EXPECT_EQ(beat.state(11.6), State::kOk);
  EXPECT_EQ(beat.state(12.1), State::kSilent);
}

TEST(Heartbeat, AnswerBeforeAnyBeatIsWrong)
{
  Heartbeat beat;
  beat.start(0.0, 0.5);
  beat.reply(0, 0.1);
  EXPECT_EQ(beat.state(0.1), Heartbeat::State::kWrong);
}

TEST(Heartbeat, TheSumIsCutToTheWidthOfTheReply)
{
  EXPECT_EQ(reply_sum(300, {0, Type::kUint16}), 300);  // wheels and wrist
  EXPECT_EQ(reply_sum(300, {0, Type::kUint8}), 44);    // base and gripper add into a uint8
  EXPECT_EQ(reply_sum(510, {0, Type::kUint8}), 254);
  EXPECT_EQ(reply_sum(300, {0, Type::kUint32}), 300);
}
