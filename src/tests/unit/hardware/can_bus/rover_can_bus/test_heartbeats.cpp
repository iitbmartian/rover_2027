#include <stdexcept>
#include <string>

#include "gtest/gtest.h"
#include "rover_can_bus/can_bus/heartbeat/heartbeats.hpp"

using rover_can_bus::Frame;
using rover_can_bus::HeartbeatSpec;
using rover_can_bus::Heartbeats;
using rover_can_bus::codec::Field;
using rover_can_bus::codec::Type;

namespace
{

constexpr int kShift = 5;
constexpr int64_t kMs = 1000000;

HeartbeatSpec spec(uint8_t node = 3)
{
  HeartbeatSpec out;
  out.node_id = node;
  out.type = 0;
  out.length = 2;
  out.first = Field{0, Type::kUint8};
  out.second = Field{1, Type::kUint8};
  out.period = 0.1;
  out.value_max = 255;
  out.seed = 1;
  return out;
}

HeartbeatSpec gated()
{
  HeartbeatSpec out = spec(5);
  out.while_type = 2;
  out.while_timeout = 0.5;
  return out;
}

}  // namespace

TEST(Heartbeats, TheFrameCarriesTheBoardsIdAndLength)
{
  Heartbeats beats({spec(3)}, kShift);
  const auto frames = beats.due(0);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].id, rover_can_bus::make_id(3, 0, kShift));
  EXPECT_EQ(frames[0].length, 2);
}

TEST(Heartbeats, TheNextOneIsDueAfterThePeriodAndNotBefore)
{
  Heartbeats beats({spec()}, kShift);
  EXPECT_EQ(beats.due(0).size(), 1u);
  EXPECT_TRUE(beats.due(1 * kMs).empty());
  EXPECT_TRUE(beats.due(99 * kMs).empty());
  EXPECT_EQ(beats.due(100 * kMs).size(), 1u);
  EXPECT_TRUE(beats.due(150 * kMs).empty());
  EXPECT_EQ(beats.due(200 * kMs).size(), 1u);
}

TEST(Heartbeats, ALateCallSendsOneAndNoBurst)
{
  Heartbeats beats({spec()}, kShift);
  beats.due(0);
  EXPECT_EQ(beats.due(1000 * kMs).size(), 1u);
  EXPECT_TRUE(beats.due(1050 * kMs).empty());
}

TEST(Heartbeats, EveryBoardIsAskedOnItsOwnAtItsOwnPeriod)
{
  HeartbeatSpec slow = spec(4);
  slow.period = 0.2;
  Heartbeats beats({spec(3), slow}, kShift);
  EXPECT_EQ(beats.due(0).size(), 2u);
  EXPECT_EQ(beats.due(100 * kMs).size(), 1u);
  EXPECT_EQ(beats.due(200 * kMs).size(), 2u);
}

TEST(Heartbeats, TheNumbersAreWithinTheMaximumAlsoAtTheMaximum)
{
  for (const int64_t max : {int64_t{0}, int64_t{1}, int64_t{255}}) {
    HeartbeatSpec s = spec();
    s.value_max = max;
    Heartbeats beats({s}, kShift);
    bool at_max = false;
    for (int i = 0; i < 400; ++i) {
      const auto frames = beats.due(i * 100 * kMs);
      ASSERT_EQ(frames.size(), 1u);
      EXPECT_LE(frames[0].data[0], max);
      EXPECT_LE(frames[0].data[1], max);
      at_max = at_max || frames[0].data[0] == max || frames[0].data[1] == max;
    }
    EXPECT_TRUE(at_max) << "value_max " << max;
  }
}

TEST(Heartbeats, TwoBoardsDrawTheirOwnNumbers)
{
  HeartbeatSpec other = spec(4);
  other.seed = 2;
  Heartbeats beats({spec(3), other}, kShift);
  bool differs = false;
  for (int i = 0; i < 20; ++i) {
    const auto frames = beats.due(i * 100 * kMs);
    differs = differs || frames[0].data[0] != frames[1].data[0] ||
      frames[0].data[1] != frames[1].data[1];
  }
  EXPECT_TRUE(differs);
}

TEST(Heartbeats, AGatedBoardIsNotAskedBeforeItsFrameIsHeard)
{
  Heartbeats beats({gated()}, kShift);
  EXPECT_TRUE(beats.due(0).empty());
  EXPECT_TRUE(beats.due(1000 * kMs).empty());
}

TEST(Heartbeats, AGatedBoardIsAskedWhileItsFramesArriveAndNotAfterTheTimeout)
{
  Heartbeats beats({gated()}, kShift);
  beats.heard(5, 2, 1000 * kMs);
  EXPECT_EQ(beats.due(1000 * kMs).size(), 1u);
  beats.heard(5, 2, 1400 * kMs);
  EXPECT_EQ(beats.due(1500 * kMs).size(), 1u);
  EXPECT_EQ(beats.due(1900 * kMs).size(), 1u);  // 500 ms after the last frame: still fresh
  EXPECT_TRUE(beats.due(2000 * kMs).empty());   // 600 ms
  beats.heard(5, 2, 3000 * kMs);                // streams again
  EXPECT_EQ(beats.due(3000 * kMs).size(), 1u);
}

TEST(Heartbeats, OtherFramesAndOtherNodesDoNotOpenTheGate)
{
  Heartbeats beats({gated(), spec(3)}, kShift);
  beats.heard(5, 1, 0);   // another type
  beats.heard(6, 2, 0);   // another node
  beats.heard(3, 2, 0);   // a board without a gate
  const auto frames = beats.due(0);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(rover_can_bus::id_node(frames[0].id, kShift), 3);
}

namespace
{

std::string why(const HeartbeatSpec & bad)
{
  try {
    Heartbeats beats({bad}, kShift);
  } catch (const std::invalid_argument & error) {
    return error.what();
  }
  return "";
}

}  // namespace

TEST(Heartbeats, AValueMaxThatDoesNotFitTheFieldsThrowsNamingTheParameter)
{
  HeartbeatSpec s = spec();
  s.value_max = 256;
  EXPECT_EQ(why(s).rfind("heartbeat.value_max", 0), 0u);
  s.value_max = 255;
  s.second.type = Type::kInt8;  // one of the two is too small
  EXPECT_EQ(why(s).rfind("heartbeat.value_max", 0), 0u);
  s.second.type = Type::kUint16;
  s.length = 3;
  s.value_max = 300;
  s.first = Field{0, Type::kUint16};
  s.second = Field{2, Type::kUint16};
  s.length = 4;
  EXPECT_EQ(why(s), "");
}

TEST(Heartbeats, FieldsOutsideTheFrameAreRefused)
{
  HeartbeatSpec s = spec();
  s.second.offset = 2;
  EXPECT_EQ(why(s).rfind("heartbeat.offset", 0), 0u);
}

TEST(Heartbeats, BadPeriodAndGateAreRefused)
{
  HeartbeatSpec s = spec();
  s.period = 0.0;
  EXPECT_EQ(why(s).rfind("heartbeat.period", 0), 0u);
  s = gated();
  s.while_timeout = 0.0;
  EXPECT_EQ(why(s).rfind("heartbeat.while_timeout", 0), 0u);
}

TEST(Heartbeats, ANodeListedTwiceIsRefused)
{
  EXPECT_THROW(Heartbeats({spec(3), spec(3)}, kShift), std::invalid_argument);
}
