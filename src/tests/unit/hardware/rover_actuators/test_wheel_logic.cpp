// The motors frame, the heartbeat numbers and the held back board of a wheel node.
#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "rover_actuators/shared/heartbeat_source.hpp"
#include "rover_actuators/stm32_blackpill/wheel/motor_frame_codec.hpp"
#include "rover_actuators/stm32_blackpill/wheel/silent_boards.hpp"

using rover_actuators::HeartbeatSource;
using rover_actuators::MotorFrameCodec;
using rover_actuators::SilentBoards;
using rover_actuators::WheelDuty;
using rover_can::codec::Data;
using rover_can::codec::Message;
using rover_can::codec::Type;

namespace
{

MotorFrameCodec codec()
{
  return MotorFrameCodec(
    Message{9, 5, {{0, Type::kInt16, 0.001}, {2, Type::kInt16, 0.001}, {4, Type::kUint8, 1.0}}});
}

std::vector<std::string> names()
{
  std::vector<std::string> out;
  for (const char * w : {"fr", "fl", "br", "bl"}) {
    out.push_back(std::string(w) + "_drive");
    out.push_back(std::string(w) + "_steer");
  }
  return out;
}

}  // namespace

TEST(MotorFrame, BytesAndSequence)
{
  uint8_t sequence = 6;
  const auto data = codec().frame({0.5, -0.25}, sequence);
  ASSERT_TRUE(data);
  EXPECT_EQ(*data, (Data{0xf4, 0x01, 0x06, 0xff, 7, 0, 0, 0}));
  sequence = 255;
  codec().frame({0.0, 0.0}, sequence);
  EXPECT_EQ(sequence, 1);  // 0 is the safe frame
}

TEST(MotorFrame, AWheelReadsItsOwnTwoJoints)
{
  WheelDuty duty;
  std::vector<double> effort{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8};
  EXPECT_EQ(codec().read(names(), effort, "br", duty), "");
  EXPECT_DOUBLE_EQ(duty.drive, 0.5);
  EXPECT_DOUBLE_EQ(duty.steer, 0.6);
  // another wheel's joints alone are enough for this one
  EXPECT_EQ(codec().read({"fr_steer", "fr_drive"}, {0.3, -0.2}, "fr", duty), "");
  EXPECT_DOUBLE_EQ(duty.drive, -0.2);
}

TEST(MotorFrame, AMissingOrBadJointOfTheWheelIsRefused)
{
  WheelDuty duty{0.5, 0.5};
  std::vector<double> effort(8, 0.0);
  for (const double bad : {1.5, -1.5, std::numeric_limits<double>::quiet_NaN()}) {
    effort[3] = bad;  // fl_steer
    EXPECT_NE(codec().read(names(), effort, "fl", duty).find("fl_steer"), std::string::npos);
  }
  EXPECT_EQ(codec().read(names(), effort, "fr", duty), "");  // fl's value is not fr's business
  duty = WheelDuty{0.5, 0.5};
  EXPECT_NE(codec().read(names(), std::vector<double>(7, 0.0), "fr", duty), "");
  auto missing = names();
  missing[0] = "other";
  EXPECT_NE(codec().read(missing, std::vector<double>(8, 0.0), "fr", duty), "");
  EXPECT_DOUBLE_EQ(duty.steer, 0.5);  // left alone
}

TEST(Heartbeat, EachBoardHasItsOwnNumbers)
{
  HeartbeatSource source(252, 1);
  source.next();
  const auto first = source.of(0);
  const auto last = source.of(3);
  EXPECT_DOUBLE_EQ(last.first, first.first + 3);
  EXPECT_DOUBLE_EQ(last.second, first.second + 3);
  EXPECT_LE(last.first, 255.0);
}

TEST(Heartbeat, TheNumbersStayInTheRangeAndChangeWithEveryDraw)
{
  HeartbeatSource source(252, 7);
  source.next();
  const auto before = source.of(0);
  bool changed = false;
  for (int i = 0; i < 20; ++i) {
    source.next();
    const auto now = source.of(0);
    EXPECT_GE(now.first, 0.0);
    EXPECT_LE(now.second, 252.0);
    changed = changed || now != before;
  }
  EXPECT_TRUE(changed);
}

TEST(SilentBoards, ABoardIsHeldOnlyWhileTheReportThatNamedItIsFresh)
{
  SilentBoards silent(4, 2.0);
  EXPECT_FALSE(silent.held(1, 5.0));  // no report yet: nothing is held
  silent.heard(10.0);
  silent.set(1, true);
  EXPECT_TRUE(silent.held(1, 11.0));
  EXPECT_FALSE(silent.held(0, 11.0));
  EXPECT_FALSE(silent.held(1, 12.5));  // the report is older than 2 s
  silent.heard(12.5);
  EXPECT_TRUE(silent.held(1, 13.0));  // a new report that still names it
  silent.set(1, false);
  EXPECT_FALSE(silent.held(1, 13.0));  // it answers again
}

TEST(SilentBoards, ABoardThatDoesNotExistIsAMistake)
{
  SilentBoards silent(4, 2.0);
  EXPECT_THROW(silent.set(4, true), std::out_of_range);
  EXPECT_THROW(silent.held(4, 0.0), std::out_of_range);
}
