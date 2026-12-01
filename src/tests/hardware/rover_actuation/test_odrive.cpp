// The ODrive start sequence, readiness and the frames of a joint command.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "rover_actuation/odrive_logic.hpp"

using rover_actuation::ArmTarget;
using rover_actuation::Change;
using rover_actuation::Data;
using rover_actuation::OdriveArm;
using rover_actuation::OdriveConfig;
using rover_actuation::OutFrame;
using rover_actuation::Refusal;
using rover_actuation::Type;

namespace
{

constexpr double kPi = 3.14159265358979323846;

OdriveConfig config()
{
  OdriveConfig c;
  c.heartbeat_error = {0, Type::kUint32};
  c.heartbeat_state = {4, Type::kUint8};
  c.heartbeat_result = {5, Type::kUint8};
  c.requested_state = {0, Type::kUint32};
  c.control_mode = {0, Type::kUint32};
  c.input_mode = {4, Type::kUint32};
  c.position = {0, Type::kFloat32};
  c.velocity_ff = {4, Type::kInt16, 0.001};
  c.velocity = {0, Type::kFloat32};
  return c;
}

Data beat(uint8_t state, uint8_t error = 0, uint8_t result = 0)
{
  return {error, 0, 0, 0, state, result, 0, 0};
}

void both_ready(OdriveArm & arm, double now)
{
  arm.heartbeat(0, beat(8), 8, now);
  arm.heartbeat(1, beat(8), 8, now);
}

float float_at(const Data & data, int offset)
{
  float value;
  std::memcpy(&value, data.data() + offset, sizeof value);
  return value;
}

int16_t int16_at(const Data & data, int offset)
{
  return static_cast<int16_t>(data[offset] | data[offset + 1] << 8);
}

std::vector<int> ids(const std::vector<OutFrame> & frames)  // node * 100 + type
{
  std::vector<int> out;
  for (const auto & f : frames) {
    out.push_back(f.spec.node_id * 100 + f.spec.type);
  }
  return out;
}

ArmTarget velocity_target(double v1, double v2)
{
  return {false, {0.0, 0.0}, {v1, v2}};
}

}  // namespace

TEST(Odrive, StartSequenceIsClosedLoopThenPositionMode)
{
  OdriveArm arm(config());
  const auto frames = arm.start_frames();
  EXPECT_EQ(ids(frames), (std::vector<int>{607, 707, 611, 711}));
  EXPECT_EQ(frames[0].spec.length, 4);
  EXPECT_EQ(frames[0].data, (Data{8, 0, 0, 0, 0, 0, 0, 0}));
  EXPECT_EQ(frames[2].data, (Data{3, 0, 0, 0, 1, 0, 0, 0}));
}

TEST(Odrive, StartSequenceRepeatsUntilTheHeartbeatConfirms)
{
  OdriveArm arm(config());
  both_ready(arm, 0.0);  // before the first send: not a confirmation of it
  EXPECT_EQ(arm.start_frames().size(), 4U);
  arm.heartbeat(0, beat(8), 8, 0.1);
  arm.heartbeat(1, beat(1), 8, 0.1);
  EXPECT_EQ(ids(arm.start_frames()), (std::vector<int>{707, 711}));
  arm.heartbeat(1, beat(8), 8, 0.2);
  EXPECT_TRUE(arm.start_frames().empty());
}

TEST(Odrive, ReadyNeedsStateErrorResultAndARecentHeartbeat)
{
  OdriveArm arm(config());
  EXPECT_FALSE(arm.ready(0, 0.0));
  EXPECT_EQ(arm.heartbeat(0, beat(8), 5, 0.0), Change::kNone);  // short
  EXPECT_FALSE(arm.ready(0, 0.0));
  EXPECT_EQ(arm.heartbeat(0, beat(8), 6, 0.0), Change::kBecameReady);
  EXPECT_TRUE(arm.ready(0, 0.5));
  EXPECT_FALSE(arm.ready(0, 0.51));
  EXPECT_EQ(arm.check(0, 0.51), Change::kLostReady);
  EXPECT_EQ(arm.check(0, 0.6), Change::kNone);
  EXPECT_EQ(arm.heartbeat(0, beat(1), 8, 1.0), Change::kNone);
  EXPECT_FALSE(arm.ready(0, 1.0));
  arm.heartbeat(0, beat(8, 1), 8, 1.1);
  EXPECT_FALSE(arm.ready(0, 1.1));
  arm.heartbeat(0, beat(8, 0, 1), 8, 1.2);
  EXPECT_FALSE(arm.ready(0, 1.2));
}

TEST(Odrive, NoCommandUntilEveryActiveAxisIsReady)
{
  OdriveArm arm(config());
  std::vector<OutFrame> frames;
  arm.heartbeat(0, beat(8), 8, 0.0);
  EXPECT_EQ(arm.command(velocity_target(1.0, 1.0), 0.0, frames), Refusal::kNotReady);
  EXPECT_TRUE(frames.empty());
  arm.heartbeat(1, beat(8), 8, 0.0);
  EXPECT_EQ(arm.command(velocity_target(1.0, 1.0), 0.0, frames), Refusal::kNone);
  EXPECT_EQ(arm.command(velocity_target(1.0, 1.0), 1.0, frames), Refusal::kNotReady);  // stale
}

TEST(Odrive, PositionUsesGearOffsetDirectionAndFeedForward)
{
  auto c = config();
  c.zero_offsets_turns = {2.0, -1.0};
  c.directions = {1.0, -1.0};
  OdriveArm arm(c);
  both_ready(arm, 0.0);
  std::vector<OutFrame> frames;
  const ArmTarget target{true, {kPi, kPi / 2}, {2 * kPi * 0.001, 2 * kPi * 0.01}};
  ASSERT_EQ(arm.command(target, 0.0, frames), Refusal::kNone);
  ASSERT_EQ(ids(frames), (std::vector<int>{611, 612, 711, 712}));  // mode first: not known
  EXPECT_FLOAT_EQ(float_at(frames[1].data, 0), 52.0F);  // 0.5 turn * 100 + 2
  EXPECT_EQ(int16_at(frames[1].data, 4), 100);  // 0.1 turn/s
  EXPECT_EQ(int16_at(frames[1].data, 6), 0);
  EXPECT_FLOAT_EQ(float_at(frames[3].data, 0), -13.5F);  // -(0.25 turn * 50) - 1
  EXPECT_EQ(int16_at(frames[3].data, 4), -500);
}

TEST(Odrive, FeedForwardIsLimitedToTheFieldNotWrapped)
{
  OdriveArm arm(config());
  both_ready(arm, 0.0);
  std::vector<OutFrame> frames;
  ASSERT_EQ(arm.command({true, {0.0, 0.0}, {10.0, -10.0}}, 0.0, frames), Refusal::kNone);
  EXPECT_EQ(int16_at(frames[1].data, 4), 32767);
  EXPECT_EQ(int16_at(frames[3].data, 4), -32768);
}

TEST(Odrive, ControlModeIsSentOnlyWhenItChanges)
{
  OdriveArm arm(config());
  both_ready(arm, 0.0);
  std::vector<OutFrame> frames;
  arm.command(velocity_target(2 * kPi, 0.0), 0.0, frames);
  ASSERT_EQ(ids(frames), (std::vector<int>{611, 613, 711, 713}));
  EXPECT_EQ(frames[0].data, (Data{2, 0, 0, 0, 1, 0, 0, 0}));
  EXPECT_FLOAT_EQ(float_at(frames[1].data, 0), 100.0F);
  EXPECT_FLOAT_EQ(float_at(frames[1].data, 4), 0.0F);
  arm.command(velocity_target(0.0, 0.0), 0.0, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{613, 713}));
  arm.command({true, {0.0, 0.0}, {0.0, 0.0}}, 0.0, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 612, 711, 712}));
}

TEST(Odrive, ControlModeIsSentAgainAfterARebootOrAGap)
{
  OdriveArm arm(config());
  both_ready(arm, 0.0);
  std::vector<OutFrame> frames;
  arm.command(velocity_target(0.0, 0.0), 0.0, frames);
  arm.heartbeat(0, beat(1), 8, 0.1);  // rebooted, idle
  arm.heartbeat(0, beat(8), 8, 0.2);
  arm.command(velocity_target(0.0, 0.0), 0.2, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 613, 713}));
  both_ready(arm, 2.0);  // a silent time nothing else noticed
  arm.command(velocity_target(0.0, 0.0), 2.0, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 613, 711, 713}));
}

TEST(Odrive, AValueThatIsNotFiniteOrDoesNotFitSendsNothingAtAll)
{
  OdriveArm arm(config());
  both_ready(arm, 0.0);
  std::vector<OutFrame> frames;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const ArmTarget & bad : {
    ArmTarget{true, {0.0, nan}, {0.0, 0.0}}, ArmTarget{true, {0.0, 0.0}, {0.0, nan}},
    ArmTarget{true, {1e39, 0.0}, {0.0, 0.0}}, velocity_target(0.0, inf)})
  {
    EXPECT_EQ(arm.command(bad, 0.0, frames), Refusal::kBadValue);
    EXPECT_TRUE(frames.empty());
  }
  // the position is not used in velocity control
  EXPECT_EQ(arm.command({false, {nan, nan}, {0.0, 0.0}}, 0.0, frames), Refusal::kNone);
  EXPECT_EQ(frames.size(), 4U);  // the refused commands did not count as having said the mode
}

TEST(Odrive, AnInactiveAxisIsNeitherStartedNorAwaitedNorCommanded)
{
  auto c = config();
  c.active = {true, false};
  OdriveArm arm(c);
  EXPECT_EQ(ids(arm.start_frames()), (std::vector<int>{607, 611}));
  EXPECT_EQ(arm.heartbeat(1, beat(8), 8, 0.0), Change::kNone);
  arm.heartbeat(0, beat(8), 8, 0.0);
  std::vector<OutFrame> frames;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  ASSERT_EQ(arm.command(velocity_target(0.0, nan), 0.0, frames), Refusal::kNone);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 613}));
}

TEST(Odrive, AnAxisThatLeavesClosedLoopIsStartedAgain)
{
  OdriveArm arm(config());
  both_ready(arm, 0.0);
  arm.start_frames();
  both_ready(arm, 0.1);  // confirmed
  EXPECT_TRUE(arm.start_frames().empty());
  arm.heartbeat(0, beat(1), 8, 0.2);  // reset, idle
  EXPECT_EQ(ids(arm.start_frames()), (std::vector<int>{607, 611}));
  arm.heartbeat(0, beat(8), 8, 0.3);
  EXPECT_TRUE(arm.start_frames().empty());
  // a silent loss seen only by the retry timer
  EXPECT_EQ(arm.check(1, 5.0), Change::kLostReady);
  EXPECT_EQ(ids(arm.start_frames()), (std::vector<int>{707, 711}));
}

TEST(Odrive, ControlModeIsSentAgainAfterThePeriodWhileCommandsFlow)
{
  OdriveArm arm(config());
  both_ready(arm, 0.0);
  std::vector<OutFrame> frames;
  arm.command(velocity_target(0.0, 0.0), 0.0, frames);
  both_ready(arm, 0.5);
  arm.command(velocity_target(0.0, 0.0), 0.5, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{613, 713}));
  both_ready(arm, 1.0);
  arm.command(velocity_target(0.0, 0.0), 1.0, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 613, 711, 713}));
  arm.command(velocity_target(0.0, 0.0), 1.5, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{613, 713}));
}
