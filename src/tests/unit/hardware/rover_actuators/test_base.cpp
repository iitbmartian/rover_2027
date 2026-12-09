// Link base command frames, byte for byte as the firmware reads them.
#include <gtest/gtest.h>

#include "rover_actuators/stm32_blackpill/motor_pair/motor_pair.hpp"

using namespace rover_actuators;  // NOLINT

namespace
{

const MotorPairLayout kCommand{{8, 18, 4}, {{0, codec::Type::kUint8}, {1, codec::Type::kUint8}, 1},
  {{2, codec::Type::kUint8}, {3, codec::Type::kUint8}, 1}, 255};

}  // namespace

TEST(Base, CommandIsDirectionAndPwmOfBothMotors)
{
  const auto frame = motor_pair_command(kCommand, -1.0, 0.4);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->spec.node_id, 8);
  EXPECT_EQ(frame->spec.type, 18);
  EXPECT_EQ(frame->spec.length, 4);
  EXPECT_EQ(frame->data, (codec::Data{0, 255, 1, 102}));
}
