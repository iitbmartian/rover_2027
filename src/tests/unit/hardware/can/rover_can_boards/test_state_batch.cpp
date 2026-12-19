// StateBatch: frames of one period make one state; a repeat, a lone frame, a frame with no period.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "rover_can_boards/board/state_batch.hpp"

namespace
{

using rover_can_boards::FrameRule;
using rover_can_boards::StateBatch;

FrameRule frame(const std::string & name, double period)
{
  FrameRule rule;
  rule.name = name;
  rule.period = period;
  return rule;
}

// The wheel board: both sensor frames every 10 ms, a status frame every second, one on request.
StateBatch wheel()
{
  const std::vector<FrameRule> frames = {
    frame("motor1_sensors", 0.01), frame("motor2_sensors", 0.01),
    frame("status", 1.0), frame("version", 0.0)};
  return StateBatch(frames);
}

TEST(StateBatch, PublishesOnceWhenBothFramesOfAGroupArrived)
{
  StateBatch batch = wheel();
  const auto first = batch.take("motor1_sensors");
  EXPECT_FALSE(first.publish_before);
  EXPECT_FALSE(first.publish_after);
  const auto second = batch.take("motor2_sensors");
  EXPECT_FALSE(second.publish_before);
  EXPECT_TRUE(second.publish_after);
}

TEST(StateBatch, TheOrderOfTheFramesDoesNotMatter)
{
  StateBatch batch = wheel();
  EXPECT_FALSE(batch.take("motor2_sensors").publish_after);
  EXPECT_TRUE(batch.take("motor1_sensors").publish_after);
}

TEST(StateBatch, HeldNamesTheFramesInTheStateInTheirArrivalOrder)
{
  StateBatch batch = wheel();
  batch.take("motor2_sensors");
  EXPECT_EQ(batch.held(), "motor2_sensors");
  batch.take("motor1_sensors");
  EXPECT_EQ(batch.held(), "motor2_sensors,motor1_sensors");
}

TEST(StateBatch, AFrameAgainBeforeTheGroupIsCompletePublishesWhatIsHeldFirst)
{
  StateBatch batch = wheel();
  batch.take("motor1_sensors");
  const auto again = batch.take("motor1_sensors");  // motor2_sensors was lost
  EXPECT_TRUE(again.publish_before);
  EXPECT_FALSE(again.publish_after);
  EXPECT_EQ(batch.held(), "motor1_sensors");
  EXPECT_TRUE(batch.take("motor2_sensors").publish_after);
}

TEST(StateBatch, AfterAPublishTheNextCycleStartsEmpty)
{
  StateBatch batch = wheel();
  batch.take("motor1_sensors");
  batch.take("motor2_sensors");
  const auto next = batch.take("motor1_sensors");
  EXPECT_FALSE(next.publish_before);
  EXPECT_FALSE(next.publish_after);
  EXPECT_EQ(batch.held(), "motor1_sensors");
}

TEST(StateBatch, AFrameWithAPeriodOfItsOwnPublishesAtOnce)
{
  StateBatch batch = wheel();
  const auto step = batch.take("status");
  EXPECT_FALSE(step.publish_before);
  EXPECT_TRUE(step.publish_after);
  EXPECT_EQ(batch.held(), "status");
}

TEST(StateBatch, AFrameWithNoPeriodPublishesAtOnce)
{
  StateBatch batch = wheel();
  EXPECT_TRUE(batch.take("version").publish_after);
}

TEST(StateBatch, ALoneFrameWhileAGroupIsHeldPublishesTheGroupFirst)
{
  StateBatch batch = wheel();
  batch.take("motor1_sensors");
  const auto step = batch.take("status");
  EXPECT_TRUE(step.publish_before);
  EXPECT_TRUE(step.publish_after);
  EXPECT_EQ(batch.held(), "status");
  EXPECT_FALSE(batch.take("motor2_sensors").publish_after);  // a new cycle, motor1 not in it
}

TEST(StateBatch, AFrameOfAnotherGroupWhileOneIsHeldPublishesTheHeldOneFirst)
{
  StateBatch batch({frame("a1", 0.01), frame("a2", 0.01), frame("b1", 0.05), frame("b2", 0.05)});
  batch.take("a1");
  const auto step = batch.take("b1");
  EXPECT_TRUE(step.publish_before);
  EXPECT_FALSE(step.publish_after);
  EXPECT_TRUE(batch.take("b2").publish_after);
}

TEST(StateBatch, AGroupOfThreeWaitsForAllThree)
{
  StateBatch batch({frame("a", 0.02), frame("b", 0.02), frame("c", 0.02)});
  EXPECT_FALSE(batch.take("a").publish_after);
  EXPECT_FALSE(batch.take("c").publish_after);
  EXPECT_TRUE(batch.take("b").publish_after);
  EXPECT_EQ(batch.held(), "a,c,b");
}

TEST(StateBatch, AnUnknownFramePublishesAtOnce)
{
  StateBatch batch = wheel();
  EXPECT_TRUE(batch.take("not_listed").publish_after);
}

TEST(StateBatch, WithNoPeriodsEveryFramePublishesAtOnceAsBefore)
{
  StateBatch batch({frame("a", 0.0), frame("b", 0.0)});
  EXPECT_TRUE(batch.take("a").publish_after);
  EXPECT_FALSE(batch.take("b").publish_before);
}

}  // namespace
