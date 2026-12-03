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

// Byte examples as the wheel firmware builds them.
TEST(WheelFirmware, SensorFrameIsTheAngleThenTheGyro)
{
  // AS5600 ANGLE registers 0x0E = 0x0A, 0x0F = 0xBC, sent low byte first; BNO055 GYR_X 0xFFF0 = -16
  const Message sensor{1, 4, {{0, Type::kUint16, 1.0, 0x0FFF}, {2, Type::kInt16}}};
  EXPECT_EQ(read(sensor, {0xBC, 0x0A, 0xF0, 0xFF}, 4), (Values{0x0ABC, -16}));
  EXPECT_EQ(read(sensor, {0xFF, 0xFF, 0, 0}, 4), (Values{4095, 0}));  // only twelve bits count
  EXPECT_FALSE(read(sensor, {0xBC, 0x0A, 0xF0}, 3));
}

TEST(WheelFirmware, SensorCheckReply)
{
  // [AS5600 STATUS, BNO055 SYS_STATUS, bno_ok, i2c errors]; bit 5 of STATUS: magnet detected
  const Message check{3, 4, {{0, Type::kUint8, 1.0, 0x20}, {1, Type::kUint8}, {2, Type::kUint8},
      {3, Type::kUint8}}};
  EXPECT_EQ(read(check, {0x27, 5, 1, 3}, 4), (Values{0x20, 5, 1, 3}));
  EXPECT_EQ(read(check, {0x17, 0, 0, 0}, 4), (Values{0, 0, 0, 0}));
}

TEST(WheelFirmware, MotorFrameAndHeartbeatReply)
{
  // TIM3 = 0xFFFF (one count below zero), TIM2 = 0x1234, ADC 0x0FFF and 0x0100
  EXPECT_EQ(
    read(kMotor, {0xFF, 0xFF, 0x34, 0x12, 0xFF, 0x0F, 0x00, 0x01}, 8),
    (Values{-1, 0x1234, 4095, 256}));
  // heartbeat [200, 100]: the board answers the uint16 sum 300
  const Message reply{6, 2, {{0, Type::kUint16}}};
  EXPECT_EQ(read(reply, {0x2C, 0x01}, 2), (Values{300}));
}

TEST(Heartbeat, TheSumIsCutToTheWidthOfTheReply)
{
  EXPECT_EQ(reply_sum(300, {0, Type::kUint16}), 300);  // wheels and wrist
  EXPECT_EQ(reply_sum(300, {0, Type::kUint8}), 44);    // base and gripper add into a uint8
  EXPECT_EQ(reply_sum(510, {0, Type::kUint8}), 254);
  EXPECT_EQ(reply_sum(300, {0, Type::kUint32}), 300);
}
