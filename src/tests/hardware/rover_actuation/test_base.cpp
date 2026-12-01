// Linear base frames: velocity command and position feedback.
#include <gtest/gtest.h>

#include <limits>

#include "rover_actuation/arm_logic.hpp"

using rover_actuation::Data;
using rover_actuation::Field;
using rover_actuation::Type;

namespace
{

const rover_actuation::BaseCommandLayout kCommand{{8, 0, 4}, {0, Type::kFloat32, 1.0}};
const Field kPosition{0, Type::kFloat32, 1.0};

}  // namespace

TEST(Base, CommandIsOneFloat)
{
  const auto frame = rover_actuation::base_command(kCommand, -2.0);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->spec.node_id, 8);
  EXPECT_EQ(frame->spec.length, 4);
  EXPECT_EQ(frame->data, (Data{0x00, 0x00, 0x00, 0xC0}));
  EXPECT_FALSE(
    rover_actuation::base_command(kCommand, std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(rover_actuation::base_command(kCommand, 1e39));
}

TEST(Base, PositionNeedsFourBytesAndAFiniteValue)
{
  const Data data{0x00, 0x00, 0xC0, 0x3F};
  const auto position = rover_actuation::base_position(kPosition, data, 4);
  ASSERT_TRUE(position);
  EXPECT_FLOAT_EQ(*position, 1.5F);
  EXPECT_FALSE(rover_actuation::base_position(kPosition, data, 3));
  EXPECT_FALSE(rover_actuation::base_position(kPosition, Data{0, 0, 0xC0, 0x7F}, 4));  // NaN
}
