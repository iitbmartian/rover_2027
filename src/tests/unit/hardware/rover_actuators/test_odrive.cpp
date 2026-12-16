// One ODrive axis: the start sequence, readiness from its odrive_status and the frames of its part
// of an arm command. Each axis has its own node and is judged alone.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "rover_actuators/odrive/odrive_logic.hpp"

using rover_actuators::AxisTarget;
using rover_actuators::Change;
using rover_can_bus::codec::Data;
using rover_actuators::OdriveAxis;
using rover_actuators::OdriveConfig;
using rover_actuators::OutFrame;
using rover_actuators::Refusal;
using rover_can_bus::codec::Type;

namespace
{

constexpr double kPi = 3.14159265358979323846;

// The values of configs/can/classes/odrive.yaml, nodes.yaml and boards/ for the shoulder (node 6)
// or the elbow (node 7): the config has no default.
OdriveConfig config(uint8_t node_id = 6, double gear_ratio = 100.0)
{
  OdriveConfig c;
  c.node_id = node_id;
  c.gear_ratio = gear_ratio;
  c.axis_state = {0, 7, 4};
  c.controller_mode = {0, 11, 8};
  c.input_pos = {0, 12, 8};
  c.input_vel = {0, 13, 8};
  c.closed_loop_state = 8;
  c.position_mode = 3;
  c.velocity_mode = 2;
  c.passthrough_input = 1;
  c.heartbeat_timeout = 0.5;
  c.requested_state = {0, Type::kUint32};
  c.control_mode = {0, Type::kUint32};
  c.input_mode = {4, Type::kUint32};
  c.position = {0, Type::kFloat32};
  c.velocity_ff = {4, Type::kInt16, 0.001};
  c.velocity = {0, Type::kFloat32};
  return c;
}

// A status as rover_sensors sends it: ready in closed loop (8), else not.
Change say(OdriveAxis & axis, uint32_t state, double now)
{
  return axis.status({0, state, 0}, state == 8, now);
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

AxisTarget velocity_target(double velocity)
{
  return {false, 0.0, velocity};
}

}  // namespace

TEST(Odrive, StartSequenceIsClosedLoopThenPositionMode)
{
  OdriveAxis axis(config());
  const auto frames = axis.start_frames();
  EXPECT_EQ(ids(frames), (std::vector<int>{607, 611}));
  EXPECT_EQ(frames[0].spec.length, 4);
  EXPECT_EQ(frames[0].data, (Data{8, 0, 0, 0, 0, 0, 0, 0}));
  EXPECT_EQ(frames[1].data, (Data{3, 0, 0, 0, 1, 0, 0, 0}));
}

TEST(Odrive, StartSequenceRepeatsUntilTheStatusConfirms)
{
  OdriveAxis axis(config());
  say(axis, 8, 0.0);  // before the first send: not a confirmation of it
  EXPECT_EQ(axis.start_frames().size(), 2U);
  say(axis, 1, 0.1);
  EXPECT_EQ(ids(axis.start_frames()), (std::vector<int>{607, 611}));
  say(axis, 8, 0.2);
  EXPECT_TRUE(axis.start_frames().empty());
}

TEST(Odrive, ReadyNeedsAStatusThatSaysSoAndIsRecent)
{
  OdriveAxis axis(config());
  EXPECT_FALSE(axis.ready(0.0));
  EXPECT_EQ(say(axis, 8, 0.0), Change::kBecameReady);
  EXPECT_TRUE(axis.ready(0.5));
  EXPECT_FALSE(axis.ready(0.51));  // the reading side went quiet
  EXPECT_EQ(axis.check(0.51), Change::kLostReady);
  EXPECT_EQ(axis.check(0.6), Change::kNone);
  EXPECT_EQ(say(axis, 1, 1.0), Change::kNone);
  EXPECT_FALSE(axis.ready(1.0));
  // ready is what the status says, whatever its numbers
  EXPECT_EQ(axis.status({0, 8, 0}, false, 1.1), Change::kNone);
  EXPECT_FALSE(axis.ready(1.1));
  say(axis, 8, 1.2);
  EXPECT_EQ(axis.status({0, 8, 0}, false, 1.3), Change::kLostReady);  // e.g. its heartbeat lost
  EXPECT_FALSE(axis.ready(1.3));
  EXPECT_EQ(axis.status({1, 1, 0}, false, 1.4), Change::kNone);
  EXPECT_EQ(axis.status().error, 1U);
}

TEST(Odrive, AnOldStatusCountsFromItsStampNotItsArrival)
{
  OdriveAxis axis(config());
  axis.status({0, 8, 0}, true, 10.0, 0.6);  // waited longer than heartbeat_timeout
  EXPECT_FALSE(axis.ready(10.0));
  axis.status({0, 8, 0}, true, 10.0, 0.4);
  EXPECT_TRUE(axis.ready(10.05));
  EXPECT_FALSE(axis.ready(10.15));  // 0.4 s of its 0.5 s were gone
  axis.status({0, 8, 0}, true, 20.0, -3.0);  // a stamp from the future gains nothing
  EXPECT_TRUE(axis.ready(20.5));
  EXPECT_FALSE(axis.ready(20.51));
}

TEST(Odrive, NoCommandUntilTheAxisIsReady)
{
  OdriveAxis axis(config());
  std::vector<OutFrame> frames;
  EXPECT_EQ(axis.command(velocity_target(1.0), 0.0, frames), Refusal::kNotReady);
  EXPECT_TRUE(frames.empty());
  say(axis, 8, 0.0);
  EXPECT_EQ(axis.command(velocity_target(1.0), 0.0, frames), Refusal::kNone);
  EXPECT_EQ(axis.command(velocity_target(1.0), 1.0, frames), Refusal::kNotReady);  // stale
}

TEST(Odrive, TheOtherAxisNotReadyDoesNotStopThisOne)
{
  OdriveAxis shoulder(config(6, 100.0));
  OdriveAxis elbow(config(7, 50.0));
  say(shoulder, 8, 0.0);
  say(elbow, 1, 0.0);  // idle, not ready
  std::vector<OutFrame> frames;
  EXPECT_EQ(shoulder.command(velocity_target(1.0), 0.0, frames), Refusal::kNone);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 613}));  // its own node id only
  EXPECT_EQ(elbow.command(velocity_target(1.0), 0.0, frames), Refusal::kNotReady);
  EXPECT_TRUE(frames.empty());
}

TEST(Odrive, PositionUsesGearOffsetDirectionAndFeedForward)
{
  auto c = config();
  c.zero_offset_turns = 2.0;
  OdriveAxis shoulder(c);
  auto e = config(7, 50.0);
  e.zero_offset_turns = -1.0;
  e.direction = -1.0;
  OdriveAxis elbow(e);
  say(shoulder, 8, 0.0);
  say(elbow, 8, 0.0);
  std::vector<OutFrame> frames;
  ASSERT_EQ(shoulder.command({true, kPi, 2 * kPi * 0.001}, 0.0, frames), Refusal::kNone);
  ASSERT_EQ(ids(frames), (std::vector<int>{611, 612}));  // mode first: not known
  EXPECT_FLOAT_EQ(float_at(frames[1].data, 0), 52.0F);  // 0.5 turn * 100 + 2
  EXPECT_EQ(int16_at(frames[1].data, 4), 100);  // 0.1 turn/s
  EXPECT_EQ(int16_at(frames[1].data, 6), 0);
  ASSERT_EQ(elbow.command({true, kPi / 2, 2 * kPi * 0.01}, 0.0, frames), Refusal::kNone);
  EXPECT_FLOAT_EQ(float_at(frames[1].data, 0), -13.5F);  // -(0.25 turn * 50) - 1
  EXPECT_EQ(int16_at(frames[1].data, 4), -500);
}

TEST(Odrive, FeedForwardIsLimitedToTheFieldNotWrapped)
{
  OdriveAxis axis(config());
  say(axis, 8, 0.0);
  std::vector<OutFrame> frames;
  ASSERT_EQ(axis.command({true, 0.0, 10.0}, 0.0, frames), Refusal::kNone);
  EXPECT_EQ(int16_at(frames[1].data, 4), 32767);
  ASSERT_EQ(axis.command({true, 0.0, -10.0}, 0.0, frames), Refusal::kNone);
  EXPECT_EQ(int16_at(frames[0].data, 4), -32768);
}

TEST(Odrive, ControlModeIsSentOnlyWhenItChanges)
{
  OdriveAxis axis(config());
  say(axis, 8, 0.0);
  std::vector<OutFrame> frames;
  axis.command(velocity_target(2 * kPi), 0.0, frames);
  ASSERT_EQ(ids(frames), (std::vector<int>{611, 613}));
  EXPECT_EQ(frames[0].data, (Data{2, 0, 0, 0, 1, 0, 0, 0}));
  EXPECT_FLOAT_EQ(float_at(frames[1].data, 0), 100.0F);
  EXPECT_FLOAT_EQ(float_at(frames[1].data, 4), 0.0F);
  axis.command(velocity_target(0.0), 0.0, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{613}));
  axis.command({true, 0.0, 0.0}, 0.0, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 612}));
}

TEST(Odrive, ControlModeIsSentAgainAfterARebootOrAGap)
{
  OdriveAxis axis(config());
  say(axis, 8, 0.0);
  std::vector<OutFrame> frames;
  axis.command(velocity_target(0.0), 0.0, frames);
  say(axis, 1, 0.1);  // rebooted, idle
  say(axis, 8, 0.2);
  axis.command(velocity_target(0.0), 0.2, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 613}));
  axis.command(velocity_target(0.0), 0.2, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{613}));
  say(axis, 8, 2.0);  // a silent time nothing else noticed
  axis.command(velocity_target(0.0), 2.0, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 613}));
}

TEST(Odrive, AValueThatIsNotFiniteOrDoesNotFitSendsNothing)
{
  OdriveAxis axis(config());
  say(axis, 8, 0.0);
  std::vector<OutFrame> frames;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const AxisTarget & bad : {
    AxisTarget{true, nan, 0.0}, AxisTarget{true, 0.0, nan}, AxisTarget{true, 1e39, 0.0},
    velocity_target(inf)})
  {
    EXPECT_EQ(axis.command(bad, 0.0, frames), Refusal::kBadValue);
    EXPECT_TRUE(frames.empty());
  }
  // the position is not used in velocity control
  EXPECT_EQ(axis.command({false, nan, 0.0}, 0.0, frames), Refusal::kNone);
  EXPECT_EQ(frames.size(), 2U);  // the refused commands did not count as having said the mode
}

TEST(Odrive, AnAxisThatLeavesClosedLoopIsStartedAgain)
{
  OdriveAxis axis(config());
  say(axis, 8, 0.0);
  axis.start_frames();
  say(axis, 8, 0.1);  // confirmed
  EXPECT_TRUE(axis.start_frames().empty());
  say(axis, 1, 0.2);  // reset, idle
  EXPECT_EQ(ids(axis.start_frames()), (std::vector<int>{607, 611}));
  say(axis, 8, 0.3);
  EXPECT_TRUE(axis.start_frames().empty());
  // a silent loss seen only by the retry timer
  EXPECT_EQ(axis.check(5.0), Change::kLostReady);
  EXPECT_EQ(ids(axis.start_frames()), (std::vector<int>{607, 611}));
}

TEST(Odrive, ControlModeIsSentAgainAfterThePeriodWhileCommandsFlow)
{
  OdriveAxis axis(config());
  say(axis, 8, 0.0);
  std::vector<OutFrame> frames;
  axis.command(velocity_target(0.0), 0.0, frames);
  say(axis, 8, 0.5);
  axis.command(velocity_target(0.0), 0.5, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{613}));
  say(axis, 8, 1.0);
  axis.command(velocity_target(0.0), 1.0, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{611, 613}));
  axis.command(velocity_target(0.0), 1.5, frames);
  EXPECT_EQ(ids(frames), (std::vector<int>{613}));
}

TEST(Odrive, NoLimitsAreSetByDefaultSoAnySpeedIsSent)
{
  OdriveAxis axis(config());
  say(axis, 8, 0.0);
  std::vector<OutFrame> frames;
  EXPECT_EQ(axis.command(velocity_target(1e6), 0.0, frames), Refusal::kNone);
  EXPECT_EQ(axis.command({true, -1e3, 0.0}, 0.0, frames), Refusal::kNone);
}

TEST(Odrive, AVelocityAboveMaxVelocityIsRefused)
{
  auto c = config();
  c.max_velocity = 1.0;
  OdriveAxis axis(c);
  say(axis, 8, 0.0);
  std::vector<OutFrame> frames;
  EXPECT_EQ(axis.command(velocity_target(1.0), 0.0, frames), Refusal::kNone);
  EXPECT_EQ(axis.command(velocity_target(-1.0), 0.0, frames), Refusal::kNone);
  EXPECT_EQ(axis.command(velocity_target(1.01), 0.0, frames), Refusal::kOutOfLimit);
  EXPECT_TRUE(frames.empty());
  // in position control the velocity is the feed forward: the same limit
  EXPECT_EQ(axis.command({true, 0.0, 2.0}, 0.0, frames), Refusal::kOutOfLimit);
}

TEST(Odrive, AnAxisOutOfItsLimitRefusesItselfOnlyNotTheOther)
{
  auto c = config();
  c.min_position = -1.0;
  c.max_position = 2.0;
  OdriveAxis shoulder(c);
  OdriveAxis elbow(config(7, 50.0));  // no limit: max is not above min
  say(shoulder, 8, 0.0);
  say(elbow, 8, 0.0);
  std::vector<OutFrame> frames;
  EXPECT_EQ(shoulder.command({true, -1.0, 0.0}, 0.0, frames), Refusal::kNone);
  EXPECT_EQ(shoulder.command({true, 2.0, 0.0}, 0.0, frames), Refusal::kNone);
  EXPECT_EQ(shoulder.command({true, 2.01, 0.0}, 0.0, frames), Refusal::kOutOfLimit);
  EXPECT_EQ(shoulder.command({true, -1.01, 0.0}, 0.0, frames), Refusal::kOutOfLimit);
  EXPECT_TRUE(frames.empty());
  // the same arm command: the elbow's part is sent
  EXPECT_EQ(elbow.command({true, 50.0, 0.0}, 0.0, frames), Refusal::kNone);
  EXPECT_EQ(ids(frames), (std::vector<int>{711, 712}));
  // the position is not used in velocity control
  EXPECT_EQ(shoulder.command({false, 9.0, 0.0}, 0.0, frames), Refusal::kNone);
}
