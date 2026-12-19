#include "gtest/gtest.h"
#include "rover_can_bus/codec/wheels.hpp"

using namespace rover_can_bus::codec;  // NOLINT

TEST(WheelNames, TopicPatterns)
{
  EXPECT_EQ(for_wheel("encoder_data_{W}", "fr"), "encoder_data_FR");
  EXPECT_EQ(for_wheel("ls_{w}", "bl"), "ls_bl");
  EXPECT_EQ(for_wheel("can/{device}/rx", "fl"), "can/fl/rx");
  EXPECT_EQ(for_wheel("drive_command", "fl"), "drive_command");
  EXPECT_EQ(kWheelNames.size(), kWheels);
}
