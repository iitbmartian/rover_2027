// One motor's direction and PWM bytes, the part every motor board command is made of.
#include <gtest/gtest.h>

#include <limits>

#include "rover_actuators/shared/motor_command.hpp"

using namespace rover_actuators;  // NOLINT

namespace
{

// direction at byte 0, PWM at byte 1, a positive command is direction 1
const MotorFields kMotor{{0, codec::Type::kUint8}, {1, codec::Type::kUint8}, 1};

}  // namespace

TEST(MotorCommand, DirectionFollowsTheSignAndPwmTheSize)
{
  codec::Data data{};
  ASSERT_TRUE(put_motor(data, kMotor, 200, 0.5));
  EXPECT_EQ(data, (codec::Data{1, 100}));
  ASSERT_TRUE(put_motor(data, kMotor, 200, -1.0));
  EXPECT_EQ(data, (codec::Data{0, 200}));
  ASSERT_TRUE(put_motor(data, kMotor, 200, 0.0));
  EXPECT_EQ(data, (codec::Data{0, 0}));  // no PWM, direction 0 whichever way the motor is wired
}

TEST(MotorCommand, AnInvertedMotorTurnsTheDirectionOver)
{
  auto motor = kMotor;
  motor.positive_direction = 0;
  codec::Data data{};
  ASSERT_TRUE(put_motor(data, motor, 255, 1.0));
  EXPECT_EQ(data, (codec::Data{0, 255}));
  ASSERT_TRUE(put_motor(data, motor, 255, -1.0));
  EXPECT_EQ(data, (codec::Data{1, 255}));
  ASSERT_TRUE(put_motor(data, motor, 255, 0.0));
  EXPECT_EQ(data, (codec::Data{0, 0}));
}

TEST(MotorCommand, ARefusedCommandLeavesTheBytesAsTheyWere)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  codec::Data data{};
  ASSERT_TRUE(put_motor(data, kMotor, 255, 1.0));
  for (const double bad : {nan, 1.01, -1.5, std::numeric_limits<double>::infinity()}) {
    EXPECT_FALSE(put_motor(data, kMotor, 255, bad));
    EXPECT_EQ(data, (codec::Data{1, 255}));
  }
  // a PWM that does not fit its byte is refused too
  EXPECT_FALSE(put_motor(data, kMotor, 300, 1.0));
  EXPECT_EQ(data, (codec::Data{1, 255}));
}

TEST(MotorCommand, OnlyAFiniteValueFromMinusOneToOneIsACommand)
{
  EXPECT_TRUE(is_command(-1.0));
  EXPECT_TRUE(is_command(0.0));
  EXPECT_TRUE(is_command(1.0));
  EXPECT_FALSE(is_command(1.0000001));
  EXPECT_FALSE(is_command(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(is_command(-std::numeric_limits<double>::infinity()));
}
