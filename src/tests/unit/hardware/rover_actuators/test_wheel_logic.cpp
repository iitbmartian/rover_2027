// The motors frame and the heartbeat numbers of the wheel boards.
#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "rover_actuators/stm32_blackpill/wheel/heartbeat_source.hpp"
#include "rover_actuators/stm32_blackpill/wheel/motor_frame_codec.hpp"

using rover_actuators::Duties;
using rover_actuators::HeartbeatSource;
using rover_actuators::MotorFrameCodec;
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

TEST(MotorFrame, AWrongCommandIsRefusedWhole)
{
  Duties duties;
  std::vector<double> effort(8, 0.5);
  EXPECT_EQ(codec().read(names(), effort, duties), "");
  EXPECT_DOUBLE_EQ(duties[3].steer, 0.5);
  for (const double bad : {1.5, -1.5, std::numeric_limits<double>::quiet_NaN()}) {
    effort[5] = bad;
    EXPECT_NE(codec().read(names(), effort, duties), "");
  }
  EXPECT_DOUBLE_EQ(duties[2].steer, 0.5);  // left alone
  EXPECT_NE(codec().read(names(), std::vector<double>(7, 0.0), duties), "");
  auto missing = names();
  missing[0] = "other";
  EXPECT_NE(codec().read(missing, std::vector<double>(8, 0.0), duties), "");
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
