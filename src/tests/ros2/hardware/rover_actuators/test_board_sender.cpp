// The sending side of the boards of a node: the heartbeat of each, the pause, the topic of each and
// the count of refused commands.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/shared/required_params.hpp"

using namespace std::chrono_literals;
using rover_actuators::Board;
using rover_actuators::BoardSender;
using rover_actuators::OutFrame;
using rover_actuators::RequiredParams;
using rover_msgs::msg::CanFrame;

namespace
{

// What configs/can/classes/wrist.yaml gives the heartbeat: two uint8 numbers, 2 bytes, type 0.
rclcpp::NodeOptions heartbeat_options(int value_max = 255, double period = 0.01)
{
  return rclcpp::NodeOptions()
         .append_parameter_override("tx_depth", 1)
         .append_parameter_override("id_shift", 5)
         .append_parameter_override("heartbeat.period", period)
         .append_parameter_override("heartbeat.type", 0)
         .append_parameter_override("heartbeat.length", 2)
         .append_parameter_override("heartbeat.value_max", value_max)
         .append_parameter_override("heartbeat.first.offset", 0)
         .append_parameter_override("heartbeat.first.type", "uint8")
         .append_parameter_override("heartbeat.first.scale", 1.0)
         .append_parameter_override("heartbeat.second.offset", 1)
         .append_parameter_override("heartbeat.second.type", "uint8")
         .append_parameter_override("heartbeat.second.scale", 1.0);
}

void spin(const std::shared_ptr<rclcpp::Node> & node, std::chrono::milliseconds time)
{
  const auto end = std::chrono::steady_clock::now() + time;
  while (std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
  }
}

}  // namespace

TEST(BoardSender, SendsHeartbeatsUnlessPaused)
{
  auto node = std::make_shared<rclcpp::Node>("sender", heartbeat_options());
  BoardSender sender(*node, RequiredParams(*node, "wrist"), std::vector<Board>{{"wrist", 9}});
  std::vector<CanFrame> got;
  auto subscription = node->create_subscription<CanFrame>(
    "can/wrist/tx", 100, [&got](CanFrame::ConstSharedPtr msg) {got.push_back(*msg);});
  sender.start();
  spin(node, 500ms);
  ASSERT_FALSE(got.empty());
  EXPECT_EQ(got.front().node_id, 9);
  EXPECT_EQ(got.front().type, 0);
  EXPECT_EQ(got.front().length, 2);
  sender.pause(true);
  spin(node, 100ms);
  got.clear();
  spin(node, 200ms);
  EXPECT_TRUE(got.empty());
}

TEST(BoardSender, EachBoardHasItsOwnTopicNodeIdAndNumbers)
{
  auto node = std::make_shared<rclcpp::Node>("sender", heartbeat_options(252));
  BoardSender sender(
    *node, RequiredParams(*node, "wheel"), std::vector<Board>{{"fr", 1}, {"fl", 2}, {"bl", 4}});
  std::vector<CanFrame> fr, fl, bl;
  const auto listen = [&node](const std::string & board, std::vector<CanFrame> & into) {
      return node->create_subscription<CanFrame>(
        "can/" + board + "/tx", 100,
        [&into](CanFrame::ConstSharedPtr msg) {into.push_back(*msg);});
    };
  auto a = listen("fr", fr);
  auto b = listen("fl", fl);
  auto c = listen("bl", bl);
  sender.start();
  spin(node, 500ms);
  ASSERT_GE(fr.size(), 3u);
  ASSERT_GE(fl.size(), 3u);
  ASSERT_GE(bl.size(), 3u);
  EXPECT_EQ(fr.front().node_id, 1);
  EXPECT_EQ(fl.front().node_id, 2);
  EXPECT_EQ(bl.front().node_id, 4);
  // one pair of random numbers for all, plus the index of the board (bl is the third)
  const auto drawn = std::min({fr.size(), fl.size(), bl.size()});
  for (std::size_t i = 0; i < drawn; ++i) {
    EXPECT_EQ(fl[i].data[0], fr[i].data[0] + 1);
    EXPECT_EQ(fl[i].data[1], fr[i].data[1] + 1);
    EXPECT_EQ(bl[i].data[0], fr[i].data[0] + 2);
    EXPECT_EQ(bl[i].data[1], fr[i].data[1] + 2);
  }
}

TEST(BoardSender, AFrameGoesToTheTopicOfItsBoardOnly)
{
  // 254 + 2 boards - 1 = 255: the largest value_max two boards fit in a byte
  auto node = std::make_shared<rclcpp::Node>("sender", heartbeat_options(254, 0.0));
  BoardSender sender(
    *node, RequiredParams(*node, "wheel"), std::vector<Board>{{"fr", 1}, {"fl", 2}});
  std::vector<CanFrame> fr, fl;
  auto a = node->create_subscription<CanFrame>(
    "can/fr/tx", 10, [&fr](CanFrame::ConstSharedPtr msg) {fr.push_back(*msg);});
  auto b = node->create_subscription<CanFrame>(
    "can/fl/tx", 10, [&fl](CanFrame::ConstSharedPtr msg) {fl.push_back(*msg);});
  EXPECT_FALSE(sender.beating());
  sender.send(1, OutFrame{{2, 9, 5}, {}});
  spin(node, 200ms);
  EXPECT_TRUE(fr.empty());
  ASSERT_EQ(fl.size(), 1u);
  EXPECT_EQ(fl.front().node_id, 2);
  EXPECT_EQ(fl.front().type, 9);
}

TEST(BoardSender, ARefusedCommandIsCountedForEveryBoard)
{
  auto node = std::make_shared<rclcpp::Node>("sender", heartbeat_options(254));
  BoardSender sender(
    *node, RequiredParams(*node, "wheel"), std::vector<Board>{{"fr", 1}, {"fl", 2}});
  sender.refuse();
  sender.refuse();
  ++sender.counts(1).refused;
  EXPECT_EQ(sender.counts(0).refused.load(), 2u);
  EXPECT_EQ(sender.counts(1).refused.load(), 3u);
}

TEST(BoardSender, AMissingHeartbeatSettingStopsTheNodeWithItsName)
{
  // id_shift is in every board file; without it the node would name id_shift first
  auto node = std::make_shared<rclcpp::Node>(
    "bare_sender", rclcpp::NodeOptions().append_parameter_override("id_shift", 5));
  try {
    BoardSender sender(*node, RequiredParams(*node, "wrist"), std::vector<Board>{{"wrist", 9}});
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("heartbeat.type"), std::string::npos);
  }
}

TEST(BoardSender, ValueMaxPlusTheBoardsHasToFitTheHeartbeat)
{
  // 253 + 3 boards - 1 = 255 fits a byte, 254 + 3 - 1 = 256 does not
  auto fits = std::make_shared<rclcpp::Node>("fits", heartbeat_options(253));
  EXPECT_NO_THROW(
    BoardSender(
      *fits, RequiredParams(*fits, "wheel"), std::vector<Board>{{"a", 1}, {"b", 2}, {"c", 3}}));
  auto too_big = std::make_shared<rclcpp::Node>("too_big", heartbeat_options(254));
  try {
    BoardSender sender(
      *too_big, RequiredParams(*too_big, "wheel"),
      std::vector<Board>{{"a", 1}, {"b", 2}, {"c", 3}});
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("value_max"), std::string::npos);
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
