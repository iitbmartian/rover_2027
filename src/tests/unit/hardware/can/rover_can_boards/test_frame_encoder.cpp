// FrameEncoder and SafeFrames: full rounding, the sign byte, the counter, send_when and unless, a
// frame partly set, values that do not fit, and the safe frames.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_boards/codec/frame_encoder.hpp"
#include "rover_can_boards/codec/safe_frames.hpp"

namespace
{

using rover_can_boards::EncodedFrame;
using rover_can_boards::Encoding;
using rover_can_boards::FieldRule;
using rover_can_boards::FrameEncoder;
using rover_can_boards::FrameRule;
using rover_can_boards::SafeFrames;
using rover_can_bus::codec::Type;
using Values = std::map<std::string, double>;

FieldRule field(const std::string & name, int offset, Type type)
{
  FieldRule rule;
  rule.name = name;
  rule.field.offset = offset;
  rule.field.type = type;
  return rule;
}

FrameEncoder::Lookup lookup(const Values & values)
{
  return [values](const std::string & name) -> std::optional<double> {
           const auto found = values.find(name);
           if (found == values.end() || std::isnan(found->second)) {
             return std::nullopt;
           }
           return found->second;
         };
}

// The wheel's motors frame: int16 duties at 1000, a sequence 1 to 255.
FrameRule wheel_motors()
{
  FrameRule rule;
  rule.name = "motors";
  rule.type = 9;
  rule.length = 5;
  rule.fields = {field("motor2.duty", 0, Type::kInt16), field("motor1.duty", 2, Type::kInt16),
    field("sequence", 4, Type::kUint8)};
  rule.fields[0].full = 1000.0;
  rule.fields[1].full = 1000.0;
  rule.fields[0].unit = "duty";
  rule.fields[1].unit = "duty";
  rule.fields[2].counter = std::make_pair(1, 255);
  rule.safe = {0, 0, 0, 0, 0};
  return rule;
}

// The gripper's motors frame: the wheel's, without the duty of a second motor, and a servo byte.
// The bytes 0 and 1 are the ones of that duty: no field claims them, so they stay 0.
FrameRule gripper_motors()
{
  FrameRule rule;
  rule.name = "motors";
  rule.type = 9;
  rule.length = 6;
  rule.fields = {field("motor1.duty", 2, Type::kInt16), field("sequence", 4, Type::kUint8),
    field("servo", 5, Type::kUint8)};
  rule.fields[0].full = 1000.0;
  rule.fields[0].unit = "duty";
  rule.fields[1].counter = std::make_pair(1, 255);
  rule.fields[2].full = 255.0;
  rule.fields[2].unit = "servo";
  rule.safe = {0, 0, 0, 0, 0, 0};
  return rule;
}

// The wrist's motors frame: uint8 pwm at 255 with a direction byte before it.
FrameRule wrist_motors()
{
  FrameRule rule;
  rule.name = "motors";
  rule.type = 18;
  rule.length = 4;
  rule.fields = {field("motor1.duty", 1, Type::kUint8), field("motor2.duty", 3, Type::kUint8)};
  rule.fields[0].full = 255.0;
  rule.fields[0].sign_offset = 0;
  rule.fields[1].full = 255.0;
  rule.fields[1].sign_offset = 2;
  rule.safe = {0, 0, 0, 0};
  return rule;
}

std::vector<uint8_t> first_bytes(const EncodedFrame & frame)
{
  return {frame.data.begin(), frame.data.begin() + frame.length};
}

TEST(FrameEncoder, FullGivesTheRawValueRoundedToTheNearest)
{
  FrameEncoder encoder({wheel_motors()});
  const Encoding half = encoder.encode(lookup({{"motor2.duty", 0.5}, {"motor1.duty", 0.0}}));
  ASSERT_EQ(half.frames.size(), 1u);
  EXPECT_EQ(first_bytes(half.frames[0]), (std::vector<uint8_t>{0xf4, 0x01, 0x00, 0x00, 0x01}));
  const Encoding up = encoder.encode(lookup({{"motor2.duty", 0.0006}, {"motor1.duty", 0.0}}));
  EXPECT_EQ(up.frames[0].data[0], 1);
  const Encoding down = encoder.encode(lookup({{"motor2.duty", 0.0004}, {"motor1.duty", 0.0}}));
  EXPECT_EQ(down.frames[0].data[0], 0);
  const Encoding negative = encoder.encode(lookup({{"motor2.duty", -0.25}, {"motor1.duty", 0.0}}));
  EXPECT_EQ(first_bytes(negative.frames[0])[0], 0x06);
  EXPECT_EQ(first_bytes(negative.frames[0])[1], 0xff);
}

TEST(FrameEncoder, EveryDutyAtZeroGivesTheSafeFrameButAServoAtZeroIsACommand)
{
  FrameEncoder wheel({wheel_motors()});
  const Encoding stop = wheel.encode(lookup({{"motor2.duty", 0.0}, {"motor1.duty", 0.0}}));
  ASSERT_EQ(stop.frames.size(), 1u);
  EXPECT_EQ(first_bytes(stop.frames[0]), (std::vector<uint8_t>{0, 0, 0, 0, 0}));  // sequence 0
  FrameEncoder gripper({gripper_motors()});
  const Encoding held = gripper.encode(lookup({{"motor1.duty", 0.0}, {"servo", 0.0}}));
  ASSERT_EQ(held.frames.size(), 1u);
  EXPECT_EQ(held.frames[0].data[4], 1);  // a numbered frame: the servo goes to its position 0
}

TEST(FrameEncoder, BytesThatNoFieldClaimsGoOutAsZero)
{
  FrameEncoder encoder({gripper_motors()});
  const Encoding found = encoder.encode(lookup({{"motor1.duty", 0.5}, {"servo", 1.0}}));
  ASSERT_EQ(found.frames.size(), 1u);
  EXPECT_EQ(
    first_bytes(found.frames[0]), (std::vector<uint8_t>{0x00, 0x00, 0xf4, 0x01, 0x01, 0xff}));
}

TEST(FrameEncoder, AGripperDutyWithoutAServoPositionIsRefusedAndAZeroDutyGivesTheSafeFrame)
{
  FrameEncoder encoder({gripper_motors()});
  const Encoding refused = encoder.encode(lookup({{"motor1.duty", 0.5}}));
  EXPECT_TRUE(refused.frames.empty());
  EXPECT_NE(refused.refusal.find("servo"), std::string::npos);
  const Encoding stop = encoder.encode(lookup({{"motor1.duty", 0.0}}));  // no servo: the stop
  ASSERT_EQ(stop.frames.size(), 1u);
  EXPECT_EQ(first_bytes(stop.frames[0]), (std::vector<uint8_t>{0, 0, 0, 0, 0, 0}));  // sequence 0
  // the stop and the refusal did not advance the counter: the next frame is the first
  const Encoding next = encoder.encode(lookup({{"motor1.duty", 0.5}, {"servo", 0.5}}));
  ASSERT_EQ(next.frames.size(), 1u);
  EXPECT_EQ(next.frames[0].data[4], 1);
}

TEST(FrameEncoder, TheCounterAdvancesPerFrameSentAndWrapsFromLastToFirst)
{
  FrameEncoder encoder({wheel_motors()});
  const auto values = lookup({{"motor2.duty", 0.1}, {"motor1.duty", 0.0}});
  std::vector<int> seen;
  for (int i = 0; i < 257; ++i) {
    seen.push_back(encoder.encode(values).frames[0].data[4]);
  }
  EXPECT_EQ(seen[0], 1);
  EXPECT_EQ(seen[253], 254);
  EXPECT_EQ(seen[254], 255);
  EXPECT_EQ(seen[255], 1);
  EXPECT_EQ(seen[256], 2);
}

TEST(FrameEncoder, ARefusedCommandLeavesTheCounterWhereItWas)
{
  FrameEncoder encoder({wheel_motors()});
  EXPECT_EQ(encoder.encode(lookup({{"motor2.duty", 0.1}, {"motor1.duty", 0.0}})).frames[0].data[4],
      1);
  EXPECT_FALSE(encoder.encode(lookup({{"motor2.duty", 100.0},
      {"motor1.duty", 0.0}})).refusal.empty());
  EXPECT_FALSE(encoder.encode(lookup({{"motor2.duty", 0.1}})).refusal.empty());
  EXPECT_EQ(encoder.encode(lookup({{"motor2.duty", 0.1}, {"motor1.duty", 0.0}})).frames[0].data[4],
      2);
}

TEST(FrameEncoder, AFramePartlySetRefusesTheCommandAndGivesNoFrame)
{
  FrameEncoder encoder({wheel_motors()});
  const Encoding found = encoder.encode(lookup({{"motor2.duty", 0.5},
        {"motor1.duty", std::nan("")}}));
  EXPECT_TRUE(found.frames.empty());
  EXPECT_NE(found.refusal.find("motor1.duty"), std::string::npos);
}

TEST(FrameEncoder, AFrameNoneOfWhoseValuesIsSetStaysOutWithoutARefusal)
{
  FrameEncoder encoder({wheel_motors()});
  const Encoding found = encoder.encode(lookup({}));
  EXPECT_TRUE(found.frames.empty());
  EXPECT_TRUE(found.refusal.empty());
}

TEST(FrameEncoder, TheSignByteIsOneForAPositiveMagnitudeAndZeroForZeroOrNegative)
{
  FrameEncoder encoder({wrist_motors()});
  const auto bytes = [&encoder](double a, double b) {
      return first_bytes(encoder.encode(lookup({{"motor1.duty", a},
                 {"motor2.duty", b}})).frames[0]);
    };
  EXPECT_EQ(bytes(1.0, -0.5), (std::vector<uint8_t>{1, 255, 0, 128}));
  EXPECT_EQ(bytes(0.0, 0.0), (std::vector<uint8_t>{0, 0, 0, 0}));
  EXPECT_EQ(bytes(0.3, -0.3), (std::vector<uint8_t>{1, 77, 0, 77}));
  EXPECT_EQ(bytes(0.001, -0.001), (std::vector<uint8_t>{0, 0, 0, 0}));
  EXPECT_EQ(bytes(-1.0, -1.0), (std::vector<uint8_t>{0, 255, 0, 255}));
}

TEST(FrameEncoder, AMagnitudeThatDoesNotFitRefusesTheCommand)
{
  FrameEncoder encoder({wrist_motors()});
  const Encoding found = encoder.encode(lookup({{"motor1.duty", 1.5}, {"motor2.duty", 0.0}}));
  EXPECT_TRUE(found.frames.empty());
  EXPECT_FALSE(found.refusal.empty());
}

TEST(FrameEncoder, AScaleDividesAndAFloat32IsWrittenAsIs)
{
  FrameRule rule;
  rule.name = "input_pos";
  rule.type = 12;
  rule.length = 8;
  rule.fields = {field("input_position", 0, Type::kFloat32),
    field("velocity_feedforward", 4, Type::kInt16)};
  rule.fields[1].scale = 0.001;
  FrameEncoder encoder({rule});
  const Encoding found = encoder.encode(
    lookup({{"input_position", 50.0}, {"velocity_feedforward", 1.0}}));
  ASSERT_EQ(found.frames.size(), 1u);
  EXPECT_EQ(first_bytes(found.frames[0]),
    (std::vector<uint8_t>{0, 0, 0x48, 0x42, 0xe8, 0x03, 0, 0}));
  EXPECT_FALSE(encoder.encode(lookup({{"input_position", 1.0}, {"velocity_feedforward", 100.0}}))
    .refusal.empty());
}

FrameRule estop()
{
  FrameRule rule;
  rule.name = "estop";
  rule.type = 2;
  rule.length = 0;
  rule.send_when = "estop";
  return rule;
}

FrameRule velocity()
{
  FrameRule rule;
  rule.name = "input_vel";
  rule.type = 13;
  rule.length = 8;
  rule.fields = {field("input_velocity", 0, Type::kFloat32)};
  rule.unless = {"input_position"};
  rule.safe = {0, 0, 0, 0, 0, 0, 0, 0};
  rule.at_start = false;
  return rule;
}

TEST(FrameEncoder, SendWhenSendsAFrameWithNoFieldsOnlyWhileTheFlagIsSet)
{
  FrameEncoder encoder({estop()});
  const Encoding sent = encoder.encode(lookup({{"estop", 1.0}}));
  ASSERT_EQ(sent.frames.size(), 1u);
  EXPECT_EQ(sent.frames[0].type, 2);
  EXPECT_EQ(sent.frames[0].length, 0);
  EXPECT_TRUE(encoder.encode(lookup({})).frames.empty());
}

TEST(FrameEncoder, UnlessHoldsAFrameBackWhileTheOtherFieldIsSet)
{
  FrameEncoder encoder({velocity()});
  EXPECT_EQ(encoder.encode(lookup({{"input_velocity", 1.0}})).frames.size(), 1u);
  const Encoding held = encoder.encode(lookup({{"input_velocity", 1.0}, {"input_position", 0.5}}));
  EXPECT_TRUE(held.frames.empty());
  EXPECT_TRUE(held.refusal.empty());
}

TEST(FrameEncoder, FramesComeInTheOrderOfTheRules)
{
  FrameEncoder encoder({estop(), velocity()});
  const Encoding found = encoder.encode(lookup({{"estop", 1.0}, {"input_velocity", 2.0}}));
  ASSERT_EQ(found.frames.size(), 2u);
  EXPECT_EQ(found.frames[0].name, "estop");
  EXPECT_EQ(found.frames[1].name, "input_vel");
}

TEST(FrameEncoder, AConstantIsCarriedByEveryFrame)
{
  FrameRule rule;
  rule.name = "tagged";
  rule.type = 5;
  rule.length = 2;
  rule.fields = {field("input_velocity", 0, Type::kUint8), field("tag", 1, Type::kUint8)};
  rule.fields[1].constant = 7.0;
  FrameEncoder encoder({rule});
  EXPECT_EQ(first_bytes(encoder.encode(lookup({{"input_velocity", 3.0}})).frames[0]),
    (std::vector<uint8_t>{3, 7}));
}

TEST(SafeFrames, AFrameWithAtStartIsDueFromTheStartAndOneWithoutAfterItWasUsed)
{
  SafeFrames safe({wheel_motors(), velocity()});
  ASSERT_EQ(safe.due().size(), 1u);
  EXPECT_EQ(safe.due()[0].name, "motors");
  EXPECT_EQ(safe.due()[0].length, 5);
  safe.sent("input_vel");
  ASSERT_EQ(safe.due().size(), 2u);
  EXPECT_EQ(safe.due()[1].name, "input_vel");
  EXPECT_EQ(safe.due()[1].length, 8);
}

TEST(SafeFrames, AFrameThatCancelsAnotherTakesItsSafeFrameBack)
{
  FrameRule position;
  position.name = "input_pos";
  position.type = 12;
  position.length = 8;
  position.cancels = {"input_vel"};
  SafeFrames safe({position, velocity()});
  safe.sent("input_vel");
  EXPECT_EQ(safe.due().size(), 1u);
  safe.sent("input_pos");
  EXPECT_TRUE(safe.due().empty());
}

TEST(SafeFrames, AFrameWithoutSafeBytesGivesNone)
{
  SafeFrames safe({estop()});
  EXPECT_TRUE(safe.due().empty());
}

TEST(FrameEncoder, AMaskedFieldsShareAByteWithoutOverwritingEachOther)
{
  FrameRule rule;
  rule.name = "flags";
  rule.type = 12;
  rule.length = 1;
  rule.fields = {field("a.time", 0, Type::kUint8), field("a.limit1", 0, Type::kUint8),
    field("a.limit2", 0, Type::kUint8)};
  rule.fields[0].field.mask = 0x3F;
  rule.fields[1].field.mask = 0x40;
  rule.fields[2].field.mask = 0x80;
  FrameEncoder encoder({rule});
  const Encoding out = encoder.encode(lookup({{"a.time", 37}, {"a.limit1", 0}, {"a.limit2", 1}}));
  ASSERT_EQ(out.frames.size(), 1u);
  EXPECT_EQ(first_bytes(out.frames[0]), (std::vector<uint8_t>{0xa5}));
}

TEST(FrameEncoder, AValueThatDoesNotFitItsMaskRefusesTheCommand)
{
  FrameRule rule;
  rule.name = "flags";
  rule.type = 12;
  rule.length = 1;
  rule.fields = {field("a.time", 0, Type::kUint8)};
  rule.fields[0].field.mask = 0x3F;
  FrameEncoder encoder({rule});
  const Encoding out = encoder.encode(lookup({{"a.time", 64}}));
  EXPECT_TRUE(out.frames.empty());
  EXPECT_FALSE(out.refusal.empty());
}

}  // namespace
