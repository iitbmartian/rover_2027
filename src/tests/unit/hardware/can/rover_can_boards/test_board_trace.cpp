// BoardTrace: which side is traced, the throttle between two lines, and the text of a line.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <string>

#include "rover_can_boards/debug/board_trace.hpp"

namespace
{

using rover_can_boards::BoardTrace;
using rover_can_boards::TracedFrame;
using rover_can_boards::TraceSide;

TEST(BoardTrace, TracesNothingUntilItIsSet)
{
  BoardTrace trace("fr");
  EXPECT_FALSE(trace.due(TraceSide::kRx, 0));
  EXPECT_FALSE(trace.due(TraceSide::kTx, 0));
}

TEST(BoardTrace, TheDirectionPicksTheSides)
{
  BoardTrace trace("fr");
  trace.set("rx", 0.0);
  EXPECT_TRUE(trace.due(TraceSide::kRx, 0));
  EXPECT_FALSE(trace.due(TraceSide::kTx, 0));
  trace.set("tx", 0.0);
  EXPECT_FALSE(trace.due(TraceSide::kRx, 0));
  EXPECT_TRUE(trace.due(TraceSide::kTx, 0));
  trace.set("both", 0.0);
  EXPECT_TRUE(trace.due(TraceSide::kRx, 0));
  EXPECT_TRUE(trace.due(TraceSide::kTx, 0));
  trace.set("none", 0.0);
  EXPECT_FALSE(trace.due(TraceSide::kRx, 0));
}

TEST(BoardTrace, TheThrottleHoldsBackALineOfTheSameSideOnly)
{
  BoardTrace trace("fr");
  trace.set("both", 0.5);
  EXPECT_TRUE(trace.due(TraceSide::kRx, 1'000'000'000));
  EXPECT_FALSE(trace.due(TraceSide::kRx, 1'400'000'000));
  EXPECT_TRUE(trace.due(TraceSide::kTx, 1'400'000'000));
  EXPECT_TRUE(trace.due(TraceSide::kRx, 1'500'000'000));
}

TEST(BoardTrace, AThrottleOfZeroLogsEveryFrame)
{
  BoardTrace trace("fr");
  trace.set("rx", 0.0);
  EXPECT_TRUE(trace.due(TraceSide::kRx, 5));
  EXPECT_TRUE(trace.due(TraceSide::kRx, 5));
}

TEST(BoardTrace, AWrongDirectionOrThrottleIsRefusedAndKeepsTheOldSettings)
{
  BoardTrace trace("fr");
  trace.set("rx", 0.25);
  EXPECT_THROW(trace.set("up", 0.0), std::invalid_argument);
  EXPECT_THROW(trace.set("rx", -1.0), std::invalid_argument);
  EXPECT_THROW(trace.set("rx", std::nan("")), std::invalid_argument);
  EXPECT_EQ(trace.direction(), "rx");
  EXPECT_DOUBLE_EQ(trace.throttle(), 0.25);
}

TEST(BoardTrace, ALineHasTheBytesAndTheFieldsByNameAndUnit)
{
  BoardTrace trace("fr");
  TracedFrame frame;
  frame.name = "motor_state";
  frame.type = 4;
  frame.length = 3;
  frame.data = {0x01, 0xAB, 0x02};
  frame.values = {{"motor1.current", 0.5, "A"}, {"motor1.encoder", 12, ""}};
  EXPECT_EQ(
    trace.line(TraceSide::kRx, frame),
    "fr rx motor_state type 4 length 3 data 01 AB 02 | motor1.current 0.5 A, motor1.encoder 12");
  EXPECT_EQ(trace.line(TraceSide::kTx, frame).substr(0, 5), "fr tx");
}

}  // namespace
