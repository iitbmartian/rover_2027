#include <cmath>
#include <limits>

#include "gtest/gtest.h"
#include "rover_can_bus/codec/codec.hpp"

using rover_can_bus::codec::Data;
using rover_can_bus::codec::decode;
using rover_can_bus::codec::encode;
using rover_can_bus::codec::Field;
using rover_can_bus::codec::Type;
using rover_can_bus::codec::type_from_name;

TEST(Codec, TypeNames)
{
  EXPECT_EQ(type_from_name("uint8"), Type::kUint8);
  EXPECT_EQ(type_from_name("float32"), Type::kFloat32);
  EXPECT_FALSE(type_from_name("double"));
  EXPECT_FALSE(type_from_name(""));
}

TEST(Codec, DecodesLittleEndianAndSigns)
{
  const Data data{0xFE, 0xFF, 0x34, 0x12, 0x00, 0x00, 0x80, 0xBF};
  EXPECT_EQ(decode(data, 8, {0, Type::kInt16}), -2);
  EXPECT_EQ(decode(data, 8, {0, Type::kUint16}), 65534);
  EXPECT_EQ(decode(data, 8, {0, Type::kInt8}), -2);
  EXPECT_EQ(decode(data, 8, {2, Type::kUint16}), 0x1234);
  EXPECT_EQ(decode(data, 8, {0, Type::kUint32}), 0x1234FFFE);
  EXPECT_EQ(decode(data, 8, {4, Type::kFloat32}), -1.0);
  EXPECT_EQ(decode(data, 8, {2, Type::kUint16, 0.5}), 0x1234 * 0.5);
  const Data minus_one{0xFF, 0xFF, 0xFF, 0xFF};
  EXPECT_EQ(decode(minus_one, 4, {0, Type::kInt32}), -1);
}

TEST(Codec, RefusesWhatIsOutsideTheFrameOrNotANumber)
{
  const Data data{0, 0, 0xC0, 0x7F};  // a float NaN
  EXPECT_FALSE(decode(data, 3, {2, Type::kInt16}));
  EXPECT_FALSE(decode(data, 8, {7, Type::kInt16}));
  EXPECT_FALSE(decode(data, 8, {-1, Type::kInt8}));
  EXPECT_FALSE(decode(data, 4, {0, Type::kFloat32}));
}

TEST(Codec, EncodesWhatDecodeReads)
{
  for (const Type type : {Type::kInt8, Type::kInt16, Type::kInt32, Type::kFloat32}) {
    Data data{};
    const Field field{1, type, 0.5};
    ASSERT_TRUE(encode(data, field, -21.0));
    EXPECT_EQ(decode(data, 8, field), -21.0);
  }
  Data data{};
  ASSERT_TRUE(encode(data, {0, Type::kUint8}, 99.6));  // rounded
  EXPECT_EQ(data[0], 100);
}

TEST(Codec, NeverWraps)
{
  Data data{1, 2, 3, 4, 5, 6, 7, 8};
  const Data before = data;
  EXPECT_FALSE(encode(data, {0, Type::kUint8}, 256));
  EXPECT_FALSE(encode(data, {0, Type::kUint8}, -1));
  EXPECT_FALSE(encode(data, {0, Type::kInt16}, 32768));
  EXPECT_FALSE(encode(data, {0, Type::kUint32}, 4294967296.0));
  EXPECT_FALSE(encode(data, {0, Type::kFloat32}, 1e39));
  EXPECT_FALSE(encode(data, {0, Type::kFloat32}, std::nan("")));
  EXPECT_FALSE(encode(data, {0, Type::kInt16}, std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(encode(data, {7, Type::kInt16}, 1));
  EXPECT_EQ(data, before);
  EXPECT_TRUE(encode(data, {0, Type::kInt16}, -32768));
  EXPECT_TRUE(encode(data, {0, Type::kUint32}, 4294967295.0));
}

TEST(Codec, AMaskKeepsOnlyItsBitsAndShiftsThemDown)
{
  const Data data{0xFF, 0xAB};
  EXPECT_EQ(decode(data, 2, {0, Type::kUint16, 1.0, 0x0FFF}), 0x0BFF);
  EXPECT_EQ(decode(data, 2, {1, Type::kUint8, 1.0, 0x20}), 1);
  EXPECT_EQ(decode(data, 2, {1, Type::kUint8, 1.0, 0x04}), 0);
  EXPECT_EQ(decode(data, 2, {1, Type::kUint8, 1.0, 0xF0}), 0x0A);
  EXPECT_EQ(decode(data, 2, {0, Type::kUint16, 1.0, 0x0FF0}), 0xBF);
}

TEST(Codec, TheShiftIsTheLowestSetBitOfTheMask)
{
  EXPECT_EQ(rover_can_bus::codec::shift_of(0xFFFFFFFF), 0);
  EXPECT_EQ(rover_can_bus::codec::shift_of(0x3F), 0);
  EXPECT_EQ(rover_can_bus::codec::shift_of(0x40), 6);
  EXPECT_EQ(rover_can_bus::codec::shift_of(0x0FF0), 4);
}

TEST(Codec, AMaskedFieldWritesItsBitsAndKeepsTheOthers)
{
  Data data{0x0F};
  EXPECT_TRUE(encode(data, {0, Type::kUint8, 1.0, 0x80}, 1));
  EXPECT_EQ(data[0], 0x8F);
  EXPECT_TRUE(encode(data, {0, Type::kUint8, 1.0, 0x3F}, 37));
  EXPECT_EQ(data[0], 0xA5);
  EXPECT_TRUE(encode(data, {0, Type::kUint8, 1.0, 0x80}, 0));
  EXPECT_EQ(data[0], 0x25);
}

TEST(Codec, AMaskedFieldRefusesAValueOutsideItsMask)
{
  Data data{0x11};
  EXPECT_FALSE(encode(data, {0, Type::kUint8, 1.0, 0x3F}, 64));
  EXPECT_FALSE(encode(data, {0, Type::kUint8, 1.0, 0x3F}, -1));
  EXPECT_FALSE(encode(data, {0, Type::kUint8, 1.0, 0x80}, 2));
  EXPECT_EQ(data[0], 0x11);
}

TEST(Codec, AMaskedFieldOverTwoBytesRoundTrips)
{
  Data data{0x00, 0xF0};
  const Field field{0, Type::kUint16, 1.0, 0x0FF0};
  EXPECT_TRUE(encode(data, field, 0xAF));
  EXPECT_EQ(data[0], 0xF0);
  EXPECT_EQ(data[1], 0xFA);
  EXPECT_EQ(decode(data, 2, field), 0xAF);
}
