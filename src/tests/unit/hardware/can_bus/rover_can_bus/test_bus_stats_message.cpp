// BusStatsMessage: the CanBusStats message from a copy of the driver's counts.
#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "rover_can_bus/can_bus/driver/driver_stats.hpp"
#include "rover_can_bus/can_bus/report/bus_stats_message.hpp"

namespace
{

using rover_can_bus::BoardName;
using rover_can_bus::BoardStats;
using rover_can_bus::BusStatsMessage;
using rover_can_bus::DriverStats;

DriverStats counted()
{
  DriverStats stats;
  stats.connected = true;
  stats.received = 100;
  stats.sent = 90;
  stats.send_failed = 2;
  stats.replaced = 7;
  stats.reconnects = 1;
  stats.kernel_dropped = 3;
  stats.error_frames = 4;
  stats.rx.on_frame_us_p50 = 10.5;
  stats.rx.on_frame_us_p99 = 63;
  stats.rx.on_frame_us_max = 200;
  stats.rx.gap_us_p99 = 1000;
  stats.tx.latency_us_p50 = 31;
  stats.tx.latency_us_p99 = 127;
  stats.tx.latency_us_max = 500;
  stats.tx.queue_wait_us_p99 = 15;
  BoardStats fr;
  fr.rx_frames = 60;
  fr.sent = 50;
  fr.replaced = 7;
  fr.refused_wrong_length = 2;
  fr.refused_stopped = 1;
  fr.safe_frames = 5;
  fr.heartbeats = 9;
  BoardStats fl;
  fl.rx_frames = 40;
  fl.refused_wrong_node = 3;
  BoardStats unlisted;
  unlisted.refused_not_in_class = 4;
  stats.boards = {{1, fr}, {2, fl}, {9, unlisted}};
  return stats;
}

}  // namespace

TEST(BusStatsMessage, CarriesTheBusCountsAndTimings)
{
  const auto msg = BusStatsMessage::build("can0", counted(), 6, 1, {});
  EXPECT_EQ(msg.bus, "can0");
  EXPECT_TRUE(msg.connected);
  EXPECT_FALSE(msg.bus_off);
  EXPECT_EQ(msg.error_level, 1);
  EXPECT_EQ(msg.received, 100u);
  EXPECT_EQ(msg.sent, 90u);
  EXPECT_EQ(msg.send_failed, 2u);
  EXPECT_EQ(msg.replaced, 7u);
  EXPECT_EQ(msg.reconnects, 1u);
  EXPECT_EQ(msg.kernel_dropped, 3u);
  EXPECT_EQ(msg.adapter_lost, 6u);
  EXPECT_EQ(msg.error_frames, 4u);
  EXPECT_EQ(msg.rx_publish_us_p50, 10u);
  EXPECT_EQ(msg.rx_publish_us_p99, 63u);
  EXPECT_EQ(msg.rx_publish_us_max, 200u);
  EXPECT_EQ(msg.rx_gap_us_p99, 1000u);
  EXPECT_EQ(msg.tx_latency_us_p50, 31u);
  EXPECT_EQ(msg.tx_latency_us_p99, 127u);
  EXPECT_EQ(msg.tx_latency_us_max, 500u);
  EXPECT_EQ(msg.queue_wait_us_p99, 15u);
  EXPECT_TRUE(msg.boards.empty());
}

TEST(BusStatsMessage, ListsTheBoardsInOrderWithZerosForOneWithoutCounts)
{
  const std::vector<BoardName> boards = {{"fl", 2}, {"fr", 1}, {"wrist", 8}};
  const auto msg = BusStatsMessage::build("can0", counted(), 0, 0, boards);
  ASSERT_EQ(msg.boards.size(), 3u);
  EXPECT_EQ(msg.boards[0].name, "fl");
  EXPECT_EQ(msg.boards[0].node_id, 2);
  EXPECT_EQ(msg.boards[0].rx_frames, 40u);
  EXPECT_EQ(msg.boards[0].refused_wrong_node, 3u);
  EXPECT_EQ(msg.boards[1].name, "fr");
  EXPECT_EQ(msg.boards[1].sent, 50u);
  EXPECT_EQ(msg.boards[1].replaced, 7u);
  EXPECT_EQ(msg.boards[1].refused_wrong_length, 2u);
  EXPECT_EQ(msg.boards[1].refused_stopped, 1u);
  EXPECT_EQ(msg.boards[1].safe_frames, 5u);
  EXPECT_EQ(msg.boards[1].heartbeats, 9u);
  EXPECT_EQ(msg.boards[2].name, "wrist");
  EXPECT_EQ(msg.boards[2].rx_frames, 0u);
  EXPECT_EQ(msg.boards[2].heartbeats, 0u);
}

TEST(BusStatsMessage, RefusedIsEveryRefusalOfEveryBoard)
{
  // 2 wrong length + 1 stopped (fr), 3 wrong node (fl), 4 not in class (a board not listed)
  EXPECT_EQ(BusStatsMessage::build("can0", counted(), 0, 0, {{"fr", 1}}).refused, 10u);
}

TEST(BusStatsMessage, ATimeAboveTheFieldIsHeldAtItsLargest)
{
  DriverStats stats;
  stats.tx.latency_us_max = 1e12;
  stats.rx.gap_us_p99 = -5;
  const auto msg = BusStatsMessage::build("can0", stats, 0, 0, {});
  EXPECT_EQ(msg.tx_latency_us_max, std::numeric_limits<uint32_t>::max());
  EXPECT_EQ(msg.rx_gap_us_p99, 0u);
}

TEST(BusStatsMessage, AStoppedBusIsToldAsNotConnected)
{
  DriverStats stats;
  stats.bus_off = true;
  const auto msg = BusStatsMessage::build("can1", stats, 0, 2, {});
  EXPECT_FALSE(msg.connected);
  EXPECT_TRUE(msg.bus_off);
  EXPECT_EQ(msg.error_level, 2);
}
