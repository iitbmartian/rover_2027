// Gripper readings, byte for byte as the firmware builds them.
#include <gtest/gtest.h>

#include <cstdint>

#include "rover_can_bus/codec/codec.hpp"

using namespace rover_can_bus::codec;  // NOLINT

TEST(Gripper, ReadingsAreLowBytesAndAZero)
{
  const Message readings{2, 5, {{0, Type::kUint8}, {1, Type::kUint8}, {2, Type::kUint8},
      {3, Type::kUint8}, {4, Type::kUint8}}};
  EXPECT_EQ(reading(readings, {0x34, 0xFF, 0xBC, 0x01, 0}, 5, UINT8_MAX),
    (Values{0x34, 255, 0xBC, 1, 0}));
  EXPECT_FALSE(reading(readings, {}, 4, UINT8_MAX));
}
