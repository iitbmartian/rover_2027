// The sending side of the boards of a node: the topic of each, no heartbeat and the count of
// refused commands.
#include <gtest/gtest.h>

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

// What every board file gives a sender: the depth of the tx topics and the id shift. No heartbeat.
rclcpp::NodeOptions sender_options()
{
  return rclcpp::NodeOptions()
         .append_parameter_override("tx_depth", 1)
         .append_parameter_override("id_shift", 5);
}

void spin(const std::shared_ptr<rclcpp::Node> & node, std::chrono::milliseconds time)
{
  const auto end = std::chrono::steady_clock::now() + time;
  while (std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
  }
}

}  // namespace

TEST(BoardSender, SendsNoHeartbeatOnItsOwn)
{
  auto node = std::make_shared<rclcpp::Node>("sender", sender_options());
  BoardSender sender(
    *node, RequiredParams(*node, "wheel"), std::vector<Board>{{"fr", 1}, {"fl", 2}});
  std::vector<CanFrame> got;
  auto a = node->create_subscription<CanFrame>(
    "can/fr/tx", 100, [&got](CanFrame::ConstSharedPtr msg) {got.push_back(*msg);});
  auto b = node->create_subscription<CanFrame>(
    "can/fl/tx", 100, [&got](CanFrame::ConstSharedPtr msg) {got.push_back(*msg);});
  spin(node, 500ms);
  EXPECT_TRUE(got.empty());
}

TEST(BoardSender, AFrameGoesToTheTopicOfItsBoardOnly)
{
  auto node = std::make_shared<rclcpp::Node>("sender", sender_options());
  BoardSender sender(
    *node, RequiredParams(*node, "wheel"), std::vector<Board>{{"fr", 1}, {"fl", 2}});
  std::vector<CanFrame> fr, fl;
  auto a = node->create_subscription<CanFrame>(
    "can/fr/tx", 10, [&fr](CanFrame::ConstSharedPtr msg) {fr.push_back(*msg);});
  auto b = node->create_subscription<CanFrame>(
    "can/fl/tx", 10, [&fl](CanFrame::ConstSharedPtr msg) {fl.push_back(*msg);});
  sender.send(1, OutFrame{{2, 9, 5}, {}});
  spin(node, 200ms);
  EXPECT_TRUE(fr.empty());
  ASSERT_EQ(fl.size(), 1u);
  EXPECT_EQ(fl.front().node_id, 2);
  EXPECT_EQ(fl.front().type, 9);
}

TEST(BoardSender, ARefusedCommandIsCountedForEveryBoard)
{
  auto node = std::make_shared<rclcpp::Node>("sender", sender_options());
  BoardSender sender(
    *node, RequiredParams(*node, "wheel"), std::vector<Board>{{"fr", 1}, {"fl", 2}});
  sender.refuse();
  sender.refuse();
  ++sender.counts(1).refused;
  EXPECT_EQ(sender.counts(0).refused.load(), 2u);
  EXPECT_EQ(sender.counts(1).refused.load(), 3u);
}

TEST(BoardSender, AMissingTxDepthStopsTheNodeWithItsName)
{
  auto node = std::make_shared<rclcpp::Node>(
    "bare_sender", rclcpp::NodeOptions().append_parameter_override("id_shift", 5));
  try {
    BoardSender sender(*node, RequiredParams(*node, "wrist"), std::vector<Board>{{"wrist", 9}});
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("tx_depth"), std::string::npos);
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
