#include <set>
#include <utility>

#include "gtest/gtest.h"
#include "rover_can_bus/codec/heartbeat_source.hpp"

using rover_can_bus::codec::HeartbeatSource;

TEST(HeartbeatSource, TheNumbersStayWithinZeroAndTheMaximum)
{
  HeartbeatSource source(252, 1);
  for (int i = 0; i < 1000; ++i) {
    source.next();
    const auto [first, second] = source.numbers();
    EXPECT_GE(first, 0.0);
    EXPECT_LE(first, 252.0);
    EXPECT_GE(second, 0.0);
    EXPECT_LE(second, 252.0);
  }
}

TEST(HeartbeatSource, TheMaximumItselfIsDrawn)
{
  HeartbeatSource source(3, 7);
  std::set<int> seen;
  for (int i = 0; i < 200; ++i) {
    source.next();
    seen.insert(static_cast<int>(source.numbers().first));
  }
  EXPECT_EQ(seen, (std::set<int>{0, 1, 2, 3}));
}

TEST(HeartbeatSource, ASeedGivesTheSameNumbersAndAnotherGivesOthers)
{
  HeartbeatSource a(255, 5);
  HeartbeatSource b(255, 5);
  HeartbeatSource c(255, 6);
  bool differs = false;
  for (int i = 0; i < 20; ++i) {
    a.next();
    b.next();
    c.next();
    EXPECT_EQ(a.numbers(), b.numbers());
    differs = differs || a.numbers() != c.numbers();
  }
  EXPECT_TRUE(differs);
}

TEST(HeartbeatSource, NoNumbersAreDrawnBeforeNext)
{
  HeartbeatSource source(255, 1);
  EXPECT_EQ(source.numbers(), (std::pair<double, double>{0.0, 0.0}));
}
