#include "gtest/gtest.h"
#include "rover_actuators/wheel_logic.hpp"

using namespace rover_actuators;  // NOLINT

TEST(WheelFrames, WritesOnlyWhatFits)
{
  const Message pwm{8, 2, {{0, Type::kUint8}, {1, Type::kUint8}}};
  EXPECT_EQ(write(pwm, {1, 200}), (Data{1, 200}));
  EXPECT_FALSE(write(pwm, {1, 256}));
  EXPECT_FALSE(write(pwm, {1}));
}

TEST(WheelCommand, Refusals)
{
  EXPECT_EQ(refusal("drive", 4, {0, 1, 254, 255}, 255), "");
  EXPECT_NE(refusal("drive", 3, {0, 0, 0, 0}, 255), "");
  EXPECT_NE(refusal("drive", 4, {0, 0, 0}, 255), "");
  EXPECT_NE(refusal("drive", 4, {0, 0, 0, 0, 0}, 255), "");
  EXPECT_NE(refusal("drive", 4, {0, 0, 0, 256}, 255), "");
  EXPECT_NE(refusal("drive", 4, {-1, 0, 0, 0}, 255), "");
  EXPECT_NE(refusal("drive", 4, {128, 0, 0, 0}, 127), "");
}
