// Wrist command frames, byte for byte as the firmware reads them.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rover_actuators/stm32_blackpill/motor_pair/motor_pair.hpp"

using namespace rover_actuators;  // NOLINT

namespace
{

// 0x12 [dir1, pwr1, dir2, pwr2] to node 9
MotorPairLayout command_layout()
{
  return {{9, 18, 4}, {{0, codec::Type::kUint8}, {1, codec::Type::kUint8}, 1},
    {{2, codec::Type::kUint8}, {3, codec::Type::kUint8}, 1}, 255};
}

}  // namespace

TEST(Wrist, CommandIsDirectionAndPwmOfBothMotors)
{
  const auto frame = motor_pair_command(command_layout(), 1.0, -0.5);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->spec.node_id, 9);
  EXPECT_EQ(frame->spec.type, 18);
  EXPECT_EQ(frame->spec.length, 4);
  EXPECT_EQ(frame->data, (codec::Data{1, 255, 0, 128}));
  EXPECT_EQ(motor_pair_command(command_layout(), 0.0, 0.2)->data, (codec::Data{0, 0, 1, 51}));
  // too small for one step of PWM: stopped, with direction 0
  EXPECT_EQ(motor_pair_command(command_layout(), 0.001, -0.001)->data, (codec::Data{}));
}

TEST(Wrist, PolarityAndFullPwmAreSettings)
{
  auto layout = command_layout();
  layout.first.positive_direction = 0;
  layout.pwm_max = 100;
  EXPECT_EQ(motor_pair_command(layout, 1.0, 1.0)->data, (codec::Data{0, 100, 1, 100}));
  EXPECT_EQ(motor_pair_command(layout, -1.0, 0.0)->data, (codec::Data{1, 100, 0, 0}));
}

TEST(Wrist, CommandsOutsideMinusOneToOneSendNothing)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(motor_pair_command(command_layout(), nan, 0.0));
  EXPECT_FALSE(motor_pair_command(command_layout(), 0.0, inf));
  EXPECT_FALSE(motor_pair_command(command_layout(), 1.01, 0.0));
  EXPECT_FALSE(motor_pair_command(command_layout(), 0.0, -1.5));
}
