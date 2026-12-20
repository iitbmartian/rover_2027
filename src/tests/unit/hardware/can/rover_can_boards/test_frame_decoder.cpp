// FrameDecoder: scale, the invalid marker, a low byte, float32, range, and the frames it refuses.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "rover_can_boards/codec/frame_decoder.hpp"

namespace
{

using rover_can_boards::Decoding;
using rover_can_boards::FieldRule;
using rover_can_boards::FrameDecoder;
using rover_can_boards::FrameRule;
using rover_can_bus::codec::Data;
using rover_can_bus::codec::Type;

FieldRule field(const std::string & name, int offset, Type type, double scale = 1.0)
{
  FieldRule rule;
  rule.name = name;
  rule.field.offset = offset;
  rule.field.type = type;
  rule.scale = scale;
  return rule;
}

// The wheel's sensors frame: type 4, 8 bytes, -32768 is unknown.
FrameRule sensors()
{
  FrameRule rule;
  rule.name = "sensors";
  rule.type = 4;
  rule.length = 8;
  rule.fields = {
    field("motor2.current", 0, Type::kInt16, 0.01), field("motor1.current", 2, Type::kInt16, 0.01),
    field("motor2.imu.gyro_rate", 4, Type::kInt16, 0.001),
    field("motor1.encoder", 6, Type::kInt16, 0.0001)};
  for (FieldRule & item : rule.fields) {
    item.invalid = -32768;
  }
  return rule;
}

Data bytes(const std::vector<uint8_t> & values)
{
  Data data{};
  for (std::size_t i = 0; i < values.size(); ++i) {
    data[i] = values[i];
  }
  return data;
}

double value_of(const Decoding & found, const std::string & name)
{
  for (const auto & item : found.values) {
    if (item.name == name) {
      return item.value;
    }
  }
  return -12345.0;
}

TEST(FrameDecoder, EveryFieldGetsItsScale)
{
  const FrameDecoder decoder({sensors()});
  const Decoding found = decoder.take(
    4, bytes({0x7d, 0x00, 0xce, 0xff, 0x2c, 0x1a, 0x88, 0x13}), 8);
  ASSERT_TRUE(found.listed);
  EXPECT_TRUE(found.refusal.empty());
  EXPECT_EQ(found.frame, "sensors");
  EXPECT_NEAR(value_of(found, "motor2.current"), 1.25, 1e-9);
  EXPECT_NEAR(value_of(found, "motor1.current"), -0.5, 1e-9);
  EXPECT_NEAR(value_of(found, "motor2.imu.gyro_rate"), 6.7, 1e-9);
  EXPECT_NEAR(value_of(found, "motor1.encoder"), 0.5, 1e-9);
}

TEST(FrameDecoder, TheInvalidMarkerGivesNanAndOnlyForItsField)
{
  const FrameDecoder decoder({sensors()});
  const Decoding found = decoder.take(
    4, bytes({0x64, 0x00, 0x9c, 0xff, 0x00, 0x80, 0x39, 0x30}), 8);
  EXPECT_TRUE(std::isnan(value_of(found, "motor2.imu.gyro_rate")));
  EXPECT_NEAR(value_of(found, "motor2.current"), 1.0, 1e-9);
  EXPECT_NEAR(value_of(found, "motor1.encoder"), 1.2345, 1e-9);
}

TEST(FrameDecoder, TheNeighbourOfTheMarkerIsAValue)
{
  const FrameDecoder decoder({sensors()});
  const Decoding found = decoder.take(
    4, bytes({0x01, 0x80, 0xff, 0x7f, 0x00, 0x00, 0x00, 0x00}), 8);
  EXPECT_NEAR(value_of(found, "motor2.current"), -327.67, 1e-9);
  EXPECT_NEAR(value_of(found, "motor1.current"), 327.67, 1e-9);
}

TEST(FrameDecoder, AOneByteFieldIsTheLowByteOfTheNumberThere)
{
  FrameRule rule;
  rule.name = "reply";
  rule.type = 6;
  rule.length = 2;
  rule.fields = {field("axis_state", 0, Type::kUint8)};
  const FrameDecoder decoder({rule});
  EXPECT_EQ(value_of(decoder.take(6, bytes({0x08, 0x01}), 2), "axis_state"), 8.0);
}

TEST(FrameDecoder, AFloat32IsReadAsItIs)
{
  FrameRule rule;
  rule.name = "estimates";
  rule.type = 9;
  rule.length = 8;
  rule.fields = {field("position_estimate", 0, Type::kFloat32),
    field("velocity_estimate", 4, Type::kFloat32)};
  const FrameDecoder decoder({rule});
  const Decoding found = decoder.take(9, bytes({0, 0, 0xc8, 0x42, 0, 0, 0x48, 0x42}), 8);
  EXPECT_EQ(value_of(found, "position_estimate"), 100.0);
  EXPECT_EQ(value_of(found, "velocity_estimate"), 50.0);
}

TEST(FrameDecoder, ARangeIsGivenNextToTheValueAndOnlyForItsField)
{
  FrameRule rule;
  rule.name = "feedback";
  rule.type = 2;
  rule.length = 4;
  rule.fields = {
    field("motor1.encoder", 0, Type::kUint16), field("motor2.encoder", 2, Type::kUint16)};
  rule.fields[1].range = 5000.0;
  const FrameDecoder decoder({rule});
  const Decoding found = decoder.take(2, bytes({0xef, 0xbe, 0x87, 0x13}), 4);
  EXPECT_EQ(value_of(found, "motor1.encoder"), 48879.0);
  EXPECT_EQ(value_of(found, "motor2.encoder"), 4999.0);
  EXPECT_EQ(value_of(found, "motor2.encoder_range"), 5000.0);
  EXPECT_EQ(value_of(found, "motor1.encoder_range"), -12345.0);
}

TEST(FrameDecoder, AShortFrameIsRefusedAndALongOneIsReadAsTheRule)
{
  const FrameDecoder decoder({sensors()});
  const Decoding shortest = decoder.take(4, bytes({1, 2, 3, 4, 5, 6, 7}), 7);
  EXPECT_TRUE(shortest.listed);
  EXPECT_FALSE(shortest.refusal.empty());
  EXPECT_TRUE(shortest.values.empty());
  EXPECT_FALSE(decoder.take(4, bytes({}), 0).refusal.empty());
  FrameRule six = sensors();
  six.length = 6;
  six.fields.pop_back();
  const FrameDecoder longer({six});
  EXPECT_TRUE(longer.take(4, bytes({1, 0, 2, 0, 3, 0, 9, 9}), 8).refusal.empty());
}

TEST(FrameDecoder, ATypeThatIsNotListedGivesNothing)
{
  const FrameDecoder decoder({sensors()});
  const Decoding found = decoder.take(20, bytes({1, 2, 3, 4, 5, 6, 7, 8}), 8);
  EXPECT_FALSE(found.listed);
  EXPECT_TRUE(found.values.empty());
}

TEST(FrameDecoder, AFloatThatIsNotANumberRefusesTheFrame)
{
  FrameRule rule;
  rule.name = "estimates";
  rule.type = 9;
  rule.length = 4;
  rule.fields = {field("position_estimate", 0, Type::kFloat32)};
  const FrameDecoder decoder({rule});
  const Decoding found = decoder.take(9, bytes({0, 0, 0xc0, 0x7f}), 4);
  EXPECT_FALSE(found.refusal.empty());
  EXPECT_TRUE(found.values.empty());
}

// The motor sensor frame of issue 164 (byte 0: 6 bit board time, two limit bits), example A and B.
FrameRule motor_sensors(const std::string & motor, double current_scale)
{
  FrameRule rule;
  rule.name = motor + "_sensors";
  rule.type = 12;
  rule.length = 8;
  rule.fields = {
    field(motor + ".board_time", 0, Type::kUint8), field(motor + ".limit1", 0, Type::kUint8),
    field(motor + ".limit2", 0, Type::kUint8),
    field(motor + ".current", 1, Type::kInt8, current_scale),
    field(motor + ".encoder", 2, Type::kUint16),
    field(motor + ".magnetic_encoder", 4, Type::kUint16),
    field(motor + ".imu.gyro_rate", 6, Type::kInt16, 0.00109083078)};
  rule.fields[0].field.mask = 0x3F;
  rule.fields[1].field.mask = 0x40;
  rule.fields[2].field.mask = 0x80;
  rule.fields[3].invalid = -128;
  rule.fields[5].invalid = 65535;
  rule.fields[6].invalid = -32768;
  return rule;
}

TEST(FrameDecoder, ExampleAFieldsShareByteZeroByTheirMasks)
{
  const FrameDecoder decoder({motor_sensors("motor1", 0.1)});
  const Decoding found = decoder.take(
    12, bytes({0xa5, 0x0f, 0x40, 0x9c, 0x00, 0x04, 0xca, 0x01}), 8);
  ASSERT_TRUE(found.refusal.empty());
  EXPECT_EQ(value_of(found, "motor1.board_time"), 37.0);
  EXPECT_EQ(value_of(found, "motor1.limit1"), 0.0);
  EXPECT_EQ(value_of(found, "motor1.limit2"), 1.0);
  EXPECT_NEAR(value_of(found, "motor1.current"), 1.5, 1e-9);
  EXPECT_EQ(value_of(found, "motor1.encoder"), 40000.0);
  EXPECT_EQ(value_of(found, "motor1.magnetic_encoder"), 1024.0);
  EXPECT_NEAR(value_of(found, "motor1.imu.gyro_rate"), 0.4996, 1e-4);
}

TEST(FrameDecoder, ExampleBGivesNanForTheMarkersOfAMissingSensor)
{
  const FrameDecoder decoder({motor_sensors("motor2", 0.25)});
  const Decoding found = decoder.take(
    12, bytes({0x26, 0xe3, 0xfa, 0xff, 0xff, 0xff, 0x00, 0x80}), 8);
  EXPECT_EQ(value_of(found, "motor2.board_time"), 38.0);
  EXPECT_NEAR(value_of(found, "motor2.current"), -7.25, 1e-9);
  EXPECT_EQ(value_of(found, "motor2.encoder"), 65530.0);
  EXPECT_TRUE(std::isnan(value_of(found, "motor2.magnetic_encoder")));
  EXPECT_TRUE(std::isnan(value_of(found, "motor2.imu.gyro_rate")));
}

TEST(FrameDecoder, TheZeroIsTakenOffBeforeTheScale)
{
  FrameRule rule;
  rule.name = "motor1_sensors";
  rule.type = 12;
  rule.length = 1;
  rule.fields = {field("motor1.current", 0, Type::kUint8, 0.25)};
  rule.fields[0].zero = 100.0;
  const FrameDecoder decoder({rule});
  EXPECT_NEAR(value_of(decoder.take(12, bytes({140}), 1), "motor1.current"), 10.0, 1e-9);
  EXPECT_NEAR(value_of(decoder.take(12, bytes({0}), 1), "motor1.current"), -25.0, 1e-9);
}

TEST(FrameDecoder, TheMarkerIsComparedAfterTheMask)
{
  FrameRule rule;
  rule.name = "flags";
  rule.type = 3;
  rule.length = 1;
  rule.fields = {field("count", 0, Type::kUint8)};
  rule.fields[0].field.mask = 0xF0;
  rule.fields[0].invalid = 0;
  const FrameDecoder decoder({rule});
  EXPECT_TRUE(std::isnan(value_of(decoder.take(3, bytes({0x0f}), 1), "count")));
  EXPECT_EQ(value_of(decoder.take(3, bytes({0x10}), 1), "count"), 1.0);
}

}  // namespace
