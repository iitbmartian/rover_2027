// Wrist readings frames, byte for byte as the firmware builds them.
#include <gtest/gtest.h>

#include <cstdint>

#include "rover_can_bus/codec/codec.hpp"

using namespace rover_can_bus::codec;  // NOLINT

namespace
{

const Message kReadings{2, 8, {{0, Type::kUint16}, {2, Type::kUint16}, {4, Type::kUint16},
    {6, Type::kUint16}}};

}  // namespace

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
