#include "gtest/gtest.h"
#include "rover_can_bus/codec/heartbeat_logic.hpp"

using namespace rover_can_bus::codec;  // NOLINT

TEST(Heartbeat, TheSumIsCutToTheWidthOfTheReply)
{
  EXPECT_EQ(reply_sum(300, {0, Type::kUint16}), 300);  // wheels and wrist
  EXPECT_EQ(reply_sum(300, {0, Type::kUint8}), 44);    // base and gripper add into a uint8
  EXPECT_EQ(reply_sum(510, {0, Type::kUint8}), 254);
  EXPECT_EQ(reply_sum(300, {0, Type::kUint32}), 300);
}
