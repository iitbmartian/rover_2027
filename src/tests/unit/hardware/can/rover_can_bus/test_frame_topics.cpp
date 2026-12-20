// FrameTopics: the rx and tx topic of each board, from the patterns of names.yaml.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "rover_can_bus/can_supervisor/links/frame_topics.hpp"

namespace
{

using rover_can_bus::supervisor::BusWatch;
using rover_can_bus::supervisor::FrameTopic;
using rover_can_bus::supervisor::FrameTopics;

BusWatch watch(const std::vector<std::string> & boards)
{
  BusWatch found;
  found.boards = boards;
  return found;
}

TEST(FrameTopics, each_board_has_its_rx_and_then_its_tx_topic)
{
  const auto found = FrameTopics::of({watch({"fr", "fl"})}, "can/{device}/rx", "can/{device}/tx");
  ASSERT_EQ(found.size(), 4u);
  EXPECT_EQ(found[0].topic, "can/fr/rx");
  EXPECT_EQ(found[0].board, "fr");
  EXPECT_EQ(found[0].direction, "rx");
  EXPECT_EQ(found[1].topic, "can/fr/tx");
  EXPECT_EQ(found[1].direction, "tx");
  EXPECT_EQ(found[2].topic, "can/fl/rx");
}

TEST(FrameTopics, the_boards_of_every_bus_come_in_bus_order)
{
  const auto found = FrameTopics::of(
    {watch({"fr"}), watch({"wrist"})}, "{device}/rx", "{device}/tx");
  ASSERT_EQ(found.size(), 4u);
  EXPECT_EQ(found[2].board, "wrist");
  EXPECT_EQ(found[3].topic, "wrist/tx");
}

TEST(FrameTopics, a_pattern_may_name_the_board_twice)
{
  const auto found = FrameTopics::of({watch({"fr"})}, "{device}/{device}", "x");
  EXPECT_EQ(found.front().topic, "fr/fr");
}

TEST(FrameTopics, each_board_has_a_health_topic_in_bus_order)
{
  const auto found = FrameTopics::health({watch({"fr"}), watch({"wrist"})}, "hw/{device}/health");
  ASSERT_EQ(found.size(), 2u);
  EXPECT_EQ(found[0].topic, "hw/fr/health");
  EXPECT_EQ(found[0].board, "fr");
  EXPECT_EQ(found[0].direction, "health");
  EXPECT_EQ(found[1].topic, "hw/wrist/health");
}

TEST(FrameTopics, no_board_gives_no_topic)
{
  EXPECT_TRUE(FrameTopics::of({watch({})}, "a", "b").empty());
}

}  // namespace
