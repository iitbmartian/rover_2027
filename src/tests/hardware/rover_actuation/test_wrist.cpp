// Wrist frames: command bytes, readings, and what is refused or ignored.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>

#include "rover_actuation/arm_logic.hpp"

using rover_actuation::Data;
using rover_actuation::Field;
using rover_actuation::Type;

namespace
{

rover_actuation::WristCommandLayout command_layout()
{
  return {{5, 0, 8}, {0, Type::kFloat32, 1.0}, {4, Type::kFloat32, 1.0}};
}

rover_actuation::WristFeedbackLayout feedback_layout()
{
  return {{0, Type::kUint8}, {1, Type::kUint8}, {2, Type::kUint8}, {3, Type::kUint8},
    {4, Type::kUint8}};
}

}  // namespace

TEST(Wrist, CommandIsTwoLittleEndianFloats)
{
  const auto frame = rover_actuation::wrist_command(command_layout(), 1.5, -2.0);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->spec.node_id, 5);
  EXPECT_EQ(frame->spec.type, 0);
  EXPECT_EQ(frame->spec.length, 8);
  const Data expected{0x00, 0x00, 0xC0, 0x3F, 0x00, 0x00, 0x00, 0xC0};
  EXPECT_EQ(frame->data, expected);
}

TEST(Wrist, ValuesThatAreNotFiniteOrDoNotFitSendNothing)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(rover_actuation::wrist_command(command_layout(), nan, 0.0));
  EXPECT_FALSE(rover_actuation::wrist_command(command_layout(), 0.0, inf));
  auto layout = command_layout();
  layout.vel_l.type = Type::kInt16;
  EXPECT_FALSE(rover_actuation::wrist_command(layout, 40000.0, 0.0));
}

TEST(Wrist, ReadingTakesTheFiveBytes)
{
  const Data data{10, 20, 200, 255, 0b1010};
  const auto reading = rover_actuation::wrist_reading(feedback_layout(), data, 5);
  ASSERT_TRUE(reading);
  EXPECT_EQ(reading->quad_1, 10);
  EXPECT_EQ(reading->quad_2, 20);
  EXPECT_EQ(reading->acs_1, 200);
  EXPECT_EQ(reading->acs_2, 255);
  EXPECT_EQ(reading->up_check, (std::array<bool, 4>{true, false, true, false}));
}

TEST(Wrist, ShortFrameIsIgnoredAndExtraUpBitsDoNotAddFlags)
{
  const Data data{1, 2, 3, 4, 0xF1};
  EXPECT_FALSE(rover_actuation::wrist_reading(feedback_layout(), data, 4));
  const auto reading = rover_actuation::wrist_reading(feedback_layout(), data, 5);
  ASSERT_TRUE(reading);
  EXPECT_EQ(reading->up_check, (std::array<bool, 4>{false, false, false, true}));
}

TEST(Wrist, AWiderLayoutNeverWrapsIntoTheByteMessage)
{
  auto layout = feedback_layout();
  layout.quad_1 = {0, Type::kUint16};
  EXPECT_FALSE(rover_actuation::wrist_reading(layout, Data{0x2C, 0x01, 0, 0, 0}, 5));  // 300
}
