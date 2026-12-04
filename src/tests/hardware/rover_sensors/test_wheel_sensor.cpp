// The frames of the wheel boards, read with the shared codec.
#include "gtest/gtest.h"
#include "rover_can/codec/codec.hpp"

using namespace rover_can::codec;  // NOLINT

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

TEST(WheelFirmware, MotorFrame)
{
  // TIM3 = 0xFFFF (one count below zero), TIM2 = 0x1234, ADC 0x0FFF and 0x0100
  EXPECT_EQ(
    read(kMotor, {0xFF, 0xFF, 0x34, 0x12, 0xFF, 0x0F, 0x00, 0x01}, 8),
    (Values{-1, 0x1234, 4095, 256}));
}
