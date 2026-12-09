// The sending side of a board: its heartbeat and its pause.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/shared/required_params.hpp"

using namespace std::chrono_literals;
using rover_actuators::BoardSender;
using rover_actuators::RequiredParams;
using rover_msgs::msg::CanFrame;

TEST(BoardSender, SendsHeartbeatsUnlessPaused)
{
  auto node = std::make_shared<rclcpp::Node>(
    "sender", rclcpp::NodeOptions().append_parameter_override("device", "wrist")
    .append_parameter_override("heartbeat.period", 0.01)
    .append_parameter_override("heartbeat.type", 0)
    .append_parameter_override("heartbeat.length", 2)
    .append_parameter_override("heartbeat.value_max", 255)
    .append_parameter_override("heartbeat.first.offset", 0)
    .append_parameter_override("heartbeat.first.type", "uint8")
    .append_parameter_override("heartbeat.first.scale", 1.0)
    .append_parameter_override("heartbeat.second.offset", 1)
    .append_parameter_override("heartbeat.second.type", "uint8")
    .append_parameter_override("heartbeat.second.scale", 1.0));
  BoardSender sender(*node, RequiredParams(*node, "wrist"));
  std::vector<CanFrame> got;
  auto subscription = node->create_subscription<CanFrame>(
    "can/wrist/tx", 100, [&got](CanFrame::ConstSharedPtr msg) {got.push_back(*msg);});
  sender.start(9);
  const auto spin = [&node](std::chrono::milliseconds time) {
      const auto end = std::chrono::steady_clock::now() + time;
      while (std::chrono::steady_clock::now() < end) {
        rclcpp::spin_some(node);
      }
    };
  spin(500ms);
  ASSERT_FALSE(got.empty());
  EXPECT_EQ(got.front().node_id, 9);
  EXPECT_EQ(got.front().type, 0);
  EXPECT_EQ(got.front().length, 2);
  sender.pause(true);
  spin(100ms);
  got.clear();
  spin(200ms);
  EXPECT_TRUE(got.empty());
}

TEST(BoardSender, AMissingHeartbeatSettingStopsTheNodeWithItsName)
{
  auto node = std::make_shared<rclcpp::Node>(
    "bare_sender", rclcpp::NodeOptions().append_parameter_override("device", "wrist"));
  try {
    BoardSender sender(*node, RequiredParams(*node, "wrist"));
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("heartbeat.type"), std::string::npos);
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
