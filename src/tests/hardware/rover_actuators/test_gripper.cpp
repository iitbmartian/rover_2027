// Gripper frames, byte for byte as the firmware reads and builds them, the stream it starts and the
// servo that is held.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rover_actuators/arm_logic.hpp"
#include "rover_actuators/gripper_logic.hpp"

using namespace rover_actuators;  // NOLINT

namespace
{

// 0x12 [N20 power, servo position, direction (0 forward)] to node 10
const GripperLayout kCommand{{10, 18, 3}, {{2, Type::kUint8}, {0, Type::kUint8}, 0}, 255,
  {1, Type::kUint8}, 0, 255};
const Message kReadings{2, 5, {{0, Type::kUint8}, {1, Type::kUint8}, {2, Type::kUint8},
    {3, Type::kUint8}, {4, Type::kUint8}}};

}  // namespace

TEST(Gripper, CommandIsPowerServoAndDirection)
{
  const auto frame = gripper_command(kCommand, 1.0, -1.0);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->spec.node_id, 10);
  EXPECT_EQ(frame->spec.type, 18);
  EXPECT_EQ(frame->spec.length, 3);
  EXPECT_EQ(frame->data, (Data{255, 0, 0}));
  EXPECT_EQ(gripper_command(kCommand, -0.5, 1.0)->data, (Data{128, 255, 1}));
  EXPECT_EQ(gripper_command(kCommand, 0.0, 0.0)->data, (Data{0, 128, 0}));  // the safe frame
}

TEST(Gripper, TheServoRangeIsASetting)
{
  auto layout = kCommand;
  layout.servo_min = 200;
  layout.servo_max = 100;  // reversed
  EXPECT_EQ(gripper_command(layout, 0.0, -1.0)->data[1], 200);
  EXPECT_EQ(gripper_command(layout, 0.0, 1.0)->data[1], 100);
}

TEST(Gripper, CommandsOutsideMinusOneToOneSendNothing)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(gripper_command(kCommand, nan, 0.0));
  EXPECT_FALSE(gripper_command(kCommand, 0.0, nan));
  EXPECT_FALSE(gripper_command(kCommand, 1.1, 0.0));
  EXPECT_FALSE(gripper_command(kCommand, 0.0, -1.1));
}

TEST(Gripper, ReadingsAreLowBytesAndAZero)
{
  EXPECT_EQ(reading(kReadings, {0x34, 0xFF, 0xBC, 0x01, 0}, 5, UINT8_MAX),
    (Values{0x34, 255, 0xBC, 1, 0}));
  EXPECT_FALSE(reading(kReadings, {}, 4, UINT8_MAX));
}

TEST(GripperStream, NeedsTwoReadingsCloseTogether)
{
  Stream stream(0.5);
  EXPECT_FALSE(stream.running(0.0));
  stream.reading(1.0);
  EXPECT_FALSE(stream.running(1.0));  // one frame: may be the answer to a sensor check
  stream.reading(1.05);
  EXPECT_TRUE(stream.running(1.5));
  EXPECT_FALSE(stream.running(1.6));
  stream.reading(3.0);
  EXPECT_FALSE(stream.running(3.0));
  stream.reading(3.05);
  EXPECT_TRUE(stream.running(3.05));
}

TEST(GripperHold, StopsKeepTheServoAfterTheCommandsStop)
{
  ServoHold hold(0.15, 0.1);
  EXPECT_FALSE(hold.due(100.0));  // never commanded: nothing to hold
  hold.command(0.5, 1.0);
  EXPECT_FALSE(hold.due(1.1));
  EXPECT_EQ(hold.due(1.16), 0.5);
  EXPECT_FALSE(hold.due(1.2));
  EXPECT_EQ(hold.due(1.27), 0.5);
  hold.command(-0.25, 1.3);
  EXPECT_FALSE(hold.due(1.4));
  EXPECT_EQ(hold.due(1.46), -0.25);
}
