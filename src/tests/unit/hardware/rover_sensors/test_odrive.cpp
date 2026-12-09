// The ODrive heartbeat and when it makes an axis ready.
#include <gtest/gtest.h>

#include <cstdint>

#include "rover_sensors/odrive/odrive_logic.hpp"

using rover_can::codec::Data;
using rover_can::codec::Type;
using rover_sensors::OdriveReadiness;
using rover_sensors::OdriveReadingConfig;

namespace
{

OdriveReadingConfig config()
{
  OdriveReadingConfig c;
  c.heartbeat_error = {0, Type::kUint32};
  c.heartbeat_state = {4, Type::kUint8};
  c.heartbeat_result = {5, Type::kUint8};
  c.closed_loop_state = 8;     // configs/can/classes/odrive.yaml settings
  c.success_result = 0;
  c.heartbeat_timeout = 0.5;   // the timeout of the heartbeat frame there
  return c;
}

Data beat(uint8_t state, uint8_t error = 0, uint8_t result = 0)
{
  return {error, 0, 0, 0, state, result, 0, 0};
}

}  // namespace

TEST(Odrive, ReadyNeedsStateErrorResultAndARecentHeartbeat)
{
  OdriveReadiness axes(config());
  EXPECT_FALSE(axes.ready(0, 0.0));
  EXPECT_FALSE(axes.heartbeat(0, beat(8), 5, 0.0));  // short
  EXPECT_FALSE(axes.ready(0, 0.0));
  const auto first = axes.heartbeat(0, beat(8), 6, 0.0);
  ASSERT_TRUE(first);
  EXPECT_TRUE(first->ready);
  EXPECT_FALSE(first->heartbeat_lost);
  EXPECT_TRUE(axes.ready(0, 0.5));
  EXPECT_FALSE(axes.ready(0, 0.51));
  EXPECT_FALSE(axes.heartbeat(0, beat(1), 8, 1.0)->ready);
  EXPECT_FALSE(axes.heartbeat(0, beat(8, 1), 8, 1.1)->ready);
  EXPECT_FALSE(axes.heartbeat(0, beat(8, 0, 1), 8, 1.2)->ready);
  const auto numbers = axes.heartbeat(0, beat(3, 2, 4), 8, 1.3);
  EXPECT_EQ(numbers->status.state, 3U);
  EXPECT_EQ(numbers->status.error, 2U);
  EXPECT_EQ(numbers->status.result, 4U);
}

TEST(Odrive, AReadyAxisThatGoesSilentIsReportedOnce)
{
  OdriveReadiness axes(config());
  EXPECT_FALSE(axes.check(0, 10.0));  // never heard
  axes.heartbeat(0, beat(8), 8, 0.0);
  EXPECT_FALSE(axes.check(0, 0.5));
  const auto lost = axes.check(0, 0.51);
  ASSERT_TRUE(lost);
  EXPECT_FALSE(lost->ready);
  EXPECT_TRUE(lost->heartbeat_lost);
  EXPECT_EQ(lost->status.state, 8U);  // the numbers last heard
  EXPECT_FALSE(axes.check(0, 0.6));
  axes.heartbeat(1, beat(1), 8, 0.0);  // not ready: nothing to lose
  EXPECT_FALSE(axes.check(1, 5.0));
}

TEST(Odrive, AnInactiveAxisIsNotRead)
{
  auto c = config();
  c.active = {true, false};
  OdriveReadiness axes(c);
  EXPECT_FALSE(axes.heartbeat(1, beat(8), 8, 0.0));
  EXPECT_FALSE(axes.ready(1, 0.0));
}
