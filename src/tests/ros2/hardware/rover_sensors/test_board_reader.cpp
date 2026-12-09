// The reading side of a board: what it counts and what it declares.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_sensors/shared/board_reader.hpp"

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
    {2, 10}, [](std::size_t, const CanFrame & msg) -> std::optional<bool> {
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
    reader.start(
      {2, 2}, [](std::size_t, const CanFrame &) {return std::optional<bool>{};}),
    std::invalid_argument);
}

TEST(BoardReader, EachBoardHasItsOwnTopicAndCounts)
{
  auto node = std::make_shared<rclcpp::Node>("several");
  BoardReader reader(*node, std::vector<std::string>{"fr", "fl"});
  std::vector<std::size_t> seen;
  reader.start(
    {2}, [&seen](std::size_t board, const CanFrame &) -> std::optional<bool> {
      seen.push_back(board);
      return true;
    });
  auto publisher = node->create_publisher<CanFrame>("can/fl/rx", 10);
  CanFrame frame;
  frame.type = 2;
  publisher->publish(frame);
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (reader.counts(1).decoded.load() == 0 && std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
  }
  EXPECT_EQ(reader.counts(1).decoded.load(), 1u);
  EXPECT_EQ(reader.counts(0).decoded.load(), 0u);
  EXPECT_EQ(seen, std::vector<std::size_t>{1});
}

TEST(BoardReader, AFaultInOneBoardDisablesThatBoardOnly)
{
  auto node = std::make_shared<rclcpp::Node>("faulty");
  BoardReader reader(*node, std::vector<std::string>{"fr", "fl"});
  std::vector<std::size_t> seen;
  reader.start(
    {2}, [&seen](std::size_t board, const CanFrame &) -> std::optional<bool> {
      seen.push_back(board);
      if (board == 0) {
        throw std::runtime_error("broken");
      }
      return true;
    });
  auto fr = node->create_publisher<CanFrame>("can/fr/rx", 10);
  auto fl = node->create_publisher<CanFrame>("can/fl/rx", 10);
  CanFrame frame;
  frame.type = 2;
  fr->publish(frame);
  fr->publish(frame);
  fl->publish(frame);
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (reader.counts(1).decoded.load() == 0 && std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(node);
  }
  rclcpp::spin_some(node);
  EXPECT_EQ(std::count(seen.begin(), seen.end(), 0u), 1);  // read once, then left alone
  EXPECT_EQ(reader.counts(1).decoded.load(), 1u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
