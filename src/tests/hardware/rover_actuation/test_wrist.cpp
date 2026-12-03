// Wrist frames, byte for byte as the firmware reads and builds them.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rover_actuation/arm_logic.hpp"

using namespace rover_actuation;  // NOLINT

namespace
{

// 0x12 [dir1, pwr1, dir2, pwr2] to node 9
MotorPairLayout command_layout()
{
  return {{9, 18, 4}, {{0, Type::kUint8}, {1, Type::kUint8}, 1},
    {{2, Type::kUint8}, {3, Type::kUint8}, 1}, 255};
}

const Message kReadings{2, 8, {{0, Type::kUint16}, {2, Type::kUint16}, {4, Type::kUint16},
    {6, Type::kUint16}}};

}  // namespace

TEST(Wrist, CommandIsDirectionAndPwmOfBothMotors)
{
  const auto frame = motor_pair_command(command_layout(), 1.0, -0.5);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->spec.node_id, 9);
  EXPECT_EQ(frame->spec.type, 18);
  EXPECT_EQ(frame->spec.length, 4);
  EXPECT_EQ(frame->data, (Data{1, 255, 0, 128}));
  EXPECT_EQ(motor_pair_command(command_layout(), 0.0, 0.2)->data, (Data{0, 0, 1, 51}));
  // too small for one step of PWM: stopped, with direction 0
  EXPECT_EQ(motor_pair_command(command_layout(), 0.001, -0.001)->data, (Data{}));
}

TEST(Wrist, PolarityAndFullPwmAreSettings)
{
  auto layout = command_layout();
  layout.first.positive_direction = 0;
  layout.pwm_max = 100;
  EXPECT_EQ(motor_pair_command(layout, 1.0, 1.0)->data, (Data{0, 100, 1, 100}));
  EXPECT_EQ(motor_pair_command(layout, -1.0, 0.0)->data, (Data{1, 100, 0, 0}));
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

TEST(Wrist, ReadingsAreTwoCountsAndTwoCurrents)
{
  // TIM3 = 0x1234, TIM2 = 0xFFFF, ADC 0x0FFF and 0x0201, low byte first
  const Data data{0x34, 0x12, 0xFF, 0xFF, 0xFF, 0x0F, 0x01, 0x02};
  EXPECT_EQ(reading(kReadings, data, 8, UINT16_MAX), (Values{0x1234, 65535, 4095, 513}));
  EXPECT_FALSE(reading(kReadings, data, 7, UINT16_MAX));
}

TEST(Wrist, ALayoutThatDoesNotFitTheMessageIsNotWrapped)
{
  auto layout = kReadings;
  layout.fields[0] = {0, Type::kInt16};
  EXPECT_FALSE(reading(layout, {0xFF, 0xFF}, 8, UINT16_MAX));  // -1
  layout.fields[0] = {0, Type::kUint16, 2.0};
  EXPECT_FALSE(reading(layout, {0xFF, 0xFF}, 8, UINT16_MAX));  // 131070
}
