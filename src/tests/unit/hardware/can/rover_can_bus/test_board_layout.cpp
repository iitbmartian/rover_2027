// FieldLayout of the supervisor: the bits of the mask shifted down, then the unknown marker.
#include <cstdint>
#include <vector>

#include "gtest/gtest.h"
#include "rover_can_bus/can_supervisor/collectors/boards/board_layout.hpp"

namespace
{

using rover_can_bus::codec::Type;
using rover_can_bus::supervisor::FieldLayout;

FieldLayout field(Type type, std::optional<int64_t> mask, std::optional<int64_t> invalid = {})
{
  FieldLayout layout;
  layout.name = "value";
  layout.type = type;
  layout.mask = mask;
  layout.invalid = invalid;
  return layout;
}

TEST(BoardLayout, a_masked_field_reads_its_bits_shifted_down)
{
  const std::vector<uint8_t> data{0xA5};
  EXPECT_EQ(field(Type::kUint8, 0x3F).read(data), 37.0);
  EXPECT_EQ(field(Type::kUint8, 0x40).read(data), 0.0);
  EXPECT_EQ(field(Type::kUint8, 0x80).read(data), 1.0);
}

TEST(BoardLayout, the_marker_is_compared_after_the_mask)
{
  const FieldLayout counted = field(Type::kUint8, 0xF0, 0);
  EXPECT_FALSE(counted.read({0x0F}));
  EXPECT_EQ(counted.read({0x10}), 1.0);
}

TEST(BoardLayout, a_field_without_a_mask_compares_the_whole_raw_value)
{
  EXPECT_FALSE(field(Type::kInt8, std::nullopt, -128).read({0x80}));
  EXPECT_EQ(field(Type::kInt8, std::nullopt, -128).read({0x7F}), 127.0);
}

}  // namespace
