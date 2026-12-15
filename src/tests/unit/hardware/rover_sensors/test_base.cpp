// Link base readings and limit switch frames, byte for byte as the firmware builds them.
#include <gtest/gtest.h>

#include <cstdint>

#include "rover_can/codec/codec.hpp"

using namespace rover_can::codec;  // NOLINT

namespace
{

const Message kReadings{2, 4, {{0, Type::kUint16}, {2, Type::kUint16}}};
const Message kLimit{10, 2, {{0, Type::kUint8}, {1, Type::kUint8}}};

}  // namespace

TEST(Base, ReadingsAreOneCountAndOneCurrent)
{
  // TIM3 = 0xBEEF, ADC 0x0ABC
  const Data data{0xEF, 0xBE, 0xBC, 0x0A};
  EXPECT_EQ(reading(kReadings, data, 4, UINT16_MAX), (Values{0xBEEF, 0x0ABC}));
  EXPECT_FALSE(reading(kReadings, data, 3, UINT16_MAX));
}

TEST(Base, LimitSwitchesAreOneByteEach)
{
  EXPECT_EQ(read(kLimit, {1, 0}, 2), (Values{1, 0}));  // data0 = PB2 (direction 0), data1 = PB10 (direction 1), 1 = pressed
  EXPECT_FALSE(read(kLimit, {1}, 1));
}
