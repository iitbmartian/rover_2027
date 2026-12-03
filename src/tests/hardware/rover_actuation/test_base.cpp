// Link base frames, byte for byte as the firmware reads and builds them.
#include <gtest/gtest.h>

#include "rover_actuation/arm_logic.hpp"

using namespace rover_actuation;  // NOLINT

namespace
{

const MotorPairLayout kCommand{{8, 18, 4}, {{0, Type::kUint8}, {1, Type::kUint8}, 1},
  {{2, Type::kUint8}, {3, Type::kUint8}, 1}, 255};
const Message kReadings{2, 6, {{0, Type::kUint16}, {2, Type::kUint16}, {4, Type::kUint16}}};
const Message kLimit{10, 2, {{0, Type::kUint8}, {1, Type::kUint8}}};

}  // namespace

TEST(Base, CommandIsDirectionAndPwmOfBothMotors)
{
  const auto frame = motor_pair_command(kCommand, -1.0, 0.4);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->spec.node_id, 8);
  EXPECT_EQ(frame->spec.type, 18);
  EXPECT_EQ(frame->spec.length, 4);
  EXPECT_EQ(frame->data, (Data{0, 255, 1, 102}));
}

TEST(Base, ReadingsAreTwoCountsAndOneCurrent)
{
  // TIM3 = 0xBEEF, TIM2 = 4999 (its top), ADC 0x0ABC
  const Data data{0xEF, 0xBE, 0x87, 0x13, 0xBC, 0x0A};
  EXPECT_EQ(reading(kReadings, data, 6, UINT16_MAX), (Values{0xBEEF, 4999, 0x0ABC}));
  EXPECT_FALSE(reading(kReadings, data, 5, UINT16_MAX));
}

TEST(Base, LimitSwitchesAreOneByteEach)
{
  EXPECT_EQ(read(kLimit, {1, 0}, 2), (Values{1, 0}));  // data0 = left, data1 = right, 1 = pressed
  EXPECT_FALSE(read(kLimit, {1}, 1));
}
