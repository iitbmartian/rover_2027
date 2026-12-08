// The reading side of a board: what it counts and what it declares.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "rover_sensors/motors/board_reader.hpp"

using namespace std::chrono_literals;
using rover_msgs::msg::CanFrame;
using rover_sensors::BoardReader;

namespace
{

rclcpp::Node::SharedPtr node_for(const char * name)
{
  return std::make_shared<rclcpp::Node>(
    name, rclcpp::NodeOptions().append_parameter_override("device", "wrist"));
}

}  // namespace

TEST(BoardReader, CountsWhatTheHandlerReadsAndNothingElse)
{
  auto node = node_for("reader");
  BoardReader reader(*node);
  reader.start(
    {2, 10}, [](const CanFrame & msg) -> std::optional<bool> {
      if (msg.type != 2 && msg.type != 10) {
        return std::nullopt;
      }
      return msg.length == 8;
    });
  auto publisher = node->create_publisher<CanFrame>("can/wrist/rx", 10);
  CanFrame frame;
  for (const auto & [type, length] : {std::pair{2, 8}, {10, 2}, {5, 8}}) {
    frame.type = static_cast<uint8_t>(type);
    frame.length = static_cast<uint8_t>(length);
    publisher->publish(frame);
  }
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (reader.counts().ignored.load() == 0 && std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
  }
  rclcpp::spin_some(node);
  EXPECT_EQ(reader.counts().decoded.load(), 1u);
  EXPECT_EQ(reader.counts().ignored.load(), 1u);
}

TEST(BoardReader, TheReadTypesMustDiffer)
{
  auto node = node_for("twice");
  BoardReader reader(*node);
  EXPECT_THROW(
    reader.start({2, 2}, [](const CanFrame &) {return std::optional<bool>{};}),
    std::invalid_argument);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
