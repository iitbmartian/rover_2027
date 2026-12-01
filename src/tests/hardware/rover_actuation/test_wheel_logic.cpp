#include <cmath>

#include "gtest/gtest.h"
#include "rover_actuation/wheel_logic.hpp"

using namespace rover_actuation;  // NOLINT

const Message kMotor{0, 8, {{0, Type::kInt16}, {2, Type::kInt16}, {4, Type::kInt16},
    {6, Type::kInt16}}};

TEST(WheelFrames, ReadsEveryFieldOrNothing)
{
  const Data data{0xFF, 0xFF, 2, 0, 3, 0, 0x00, 0x80};
  EXPECT_EQ(read(kMotor, data, 8), (Values{-1, 2, 3, -32768}));
  EXPECT_FALSE(read(kMotor, data, 7));  // short
  EXPECT_FALSE(read({0, 4, {{0, Type::kFloat32}}}, {0, 0, 0xC0, 0x7F}, 4));        // NaN
  EXPECT_FALSE(read({0, 4, {{0, Type::kUint32}}}, {0, 0, 0, 0xFF}, 4));            // over int32
}

TEST(WheelFrames, WritesOnlyWhatFits)
{
  const Message pwm{8, 2, {{0, Type::kUint8}, {1, Type::kUint8}}};
  EXPECT_EQ(write(pwm, {1, 200}), (Data{1, 200}));
  EXPECT_FALSE(write(pwm, {1, 256}));
  EXPECT_FALSE(write(pwm, {1}));
}

TEST(WheelCommand, Refusals)
{
  EXPECT_EQ(refusal("drive", 4, {0, 1, 254, 255}, 255), "");
  EXPECT_NE(refusal("drive", 3, {0, 0, 0, 0}, 255), "");
  EXPECT_NE(refusal("drive", 4, {0, 0, 0}, 255), "");
  EXPECT_NE(refusal("drive", 4, {0, 0, 0, 0, 0}, 255), "");
  EXPECT_NE(refusal("drive", 4, {0, 0, 0, 256}, 255), "");
  EXPECT_NE(refusal("drive", 4, {-1, 0, 0, 0}, 255), "");
  EXPECT_NE(refusal("drive", 4, {128, 0, 0, 0}, 127), "");
}

TEST(WheelHeartbeat, SilentWrongAndRight)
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

TEST(WheelHeartbeat, AnswerBeforeAnyBeatIsWrong)
{
  Heartbeat beat;
  beat.start(0.0, 0.5);
  beat.reply(0, 0.1);
  EXPECT_EQ(beat.state(0.1), Heartbeat::State::kWrong);
}
