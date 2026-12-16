// Link base readings and limit switch frames, byte for byte as the firmware builds them.
#include <gtest/gtest.h>

#include <cstdint>

#include "rover_can_bus/codec/codec.hpp"

using namespace rover_can_bus::codec;  // NOLINT

namespace
{

const Message kReadings{2, 6, {{0, Type::kUint16}, {2, Type::kUint16}, {4, Type::kUint16}}};
const Message kLimit{10, 2, {{0, Type::kUint8}, {1, Type::kUint8}}};

}  // namespace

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
