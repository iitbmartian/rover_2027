// FrameTrace: which frames are logged, in which direction and how often.
#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_bus/report/frame_trace.hpp"

namespace
{

using rover_can_bus::Frame;
using rover_can_bus::FrameTrace;
using rover_can_bus::TraceDirection;

constexpr int kShift = 5;
constexpr int64_t kSecond = 1000000000;

Frame motors()
{
  Frame f;
  f.id = rover_can_bus::make_id(1, 9, kShift);
  f.length = 2;
  f.data[0] = 0x01;
  f.data[1] = 0xAB;
  return f;
}

class FrameTraceTest : public ::testing::Test
{
protected:
  FrameTraceTest()
  : trace([this](TraceDirection d, const std::string & line) {note(d, line);}, kShift) {}

  void note(TraceDirection direction, const std::string & line)
  {
    lines.emplace_back(direction, line);
  }

  std::vector<std::pair<TraceDirection, std::string>> lines;
  FrameTrace trace;
};

}  // namespace

TEST_F(FrameTraceTest, AnEmptyListLogsNothing)
{
  trace.set({}, "both", 0.0);
  trace.rx("fr", motors(), kSecond);
  trace.tx("fr", motors(), kSecond);
  trace.set({""}, "both", 0.0);  // an empty name is no board
  trace.rx("fr", motors(), 2 * kSecond);
  EXPECT_TRUE(lines.empty());
}

TEST_F(FrameTraceTest, ABoardThatIsNotListedOrUnknownLogsNothing)
{
  trace.set({"nobody", "fl"}, "both", 0.0);
  trace.rx("fr", motors(), kSecond);
  trace.tx("fr", motors(), kSecond);
  EXPECT_TRUE(lines.empty());
  trace.rx("fl", motors(), kSecond);
  EXPECT_EQ(lines.size(), 1u);
}

TEST_F(FrameTraceTest, TheDirectionPicksWhatIsLogged)
{
  trace.set({"fr"}, "rx", 0.0);
  trace.rx("fr", motors(), kSecond);
  trace.tx("fr", motors(), kSecond);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(lines[0].first, TraceDirection::kRx);
  EXPECT_EQ(lines[0].second, "fr rx type 9 length 2 data 01 AB");

  lines.clear();
  trace.set({"fr"}, "tx", 0.0);
  trace.rx("fr", motors(), kSecond);
  trace.tx("fr", motors(), kSecond);
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_EQ(lines[0].first, TraceDirection::kTx);
  EXPECT_EQ(lines[0].second, "fr tx type 9 length 2 data 01 AB");

  lines.clear();
  trace.set({"fr"}, "both", 0.0);
  trace.rx("fr", motors(), kSecond);
  trace.tx("fr", motors(), kSecond);
  EXPECT_EQ(lines.size(), 2u);
}

TEST_F(FrameTraceTest, AtMostOneLinePerBoardAndDirectionInAThrottle)
{
  trace.set({"fr", "fl"}, "both", 1.0);
  trace.rx("fr", motors(), kSecond);
  trace.rx("fr", motors(), kSecond + kSecond / 2);  // inside the second
  trace.rx("fl", motors(), kSecond + kSecond / 2);  // another board
  trace.tx("fr", motors(), kSecond + kSecond / 2);  // another direction
  EXPECT_EQ(lines.size(), 3u);
  trace.rx("fr", motors(), 2 * kSecond);  // a full second after the first
  EXPECT_EQ(lines.size(), 4u);
}

TEST_F(FrameTraceTest, ANewSettingStartsTheThrottleAgain)
{
  trace.set({"fr"}, "rx", 10.0);
  trace.rx("fr", motors(), kSecond);
  trace.rx("fr", motors(), 2 * kSecond);
  EXPECT_EQ(lines.size(), 1u);
  trace.set({"fr"}, "rx", 10.0);
  trace.rx("fr", motors(), 3 * kSecond);
  EXPECT_EQ(lines.size(), 2u);
}

TEST_F(FrameTraceTest, ADirectionThatIsNeitherIsRefused)
{
  EXPECT_THROW(trace.set({"fr"}, "up", 0.0), std::invalid_argument);
  EXPECT_FALSE(FrameTrace::valid_direction(""));
  EXPECT_TRUE(FrameTrace::valid_direction("both"));
}
