// The frame settings every ODrive actuator node reads: they have no default (the depths and the
// limits of the bus included), so each test sets what it reads, and the settings that stop the node
// name their parameter.
#include <gtest/gtest.h>

#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/frame_params.hpp"
#include "rover_actuators/shared/required_params.hpp"

using namespace rover_actuators;  // NOLINT

namespace
{

std::shared_ptr<rclcpp::Node> node_with(std::initializer_list<rclcpp::Parameter> values = {})
{
  return std::make_shared<rclcpp::Node>(
    "frame_params",
    rclcpp::NodeOptions().parameter_overrides(std::vector<rclcpp::Parameter>(values)));
}

}  // namespace

TEST(FrameParams, AFrameTakesItsTypeAndLengthFromTheSettings)
{
  auto node = node_with({{"command.type", 20}, {"command.length", 3}, {"id_shift", 5}});
  const RequiredParams required(*node, "odrive");
  const auto frame = frame_param(required, "command", 9);
  EXPECT_EQ(frame.node_id, 9);
  EXPECT_EQ(frame.type, 20);
  EXPECT_EQ(frame.length, 3);
}

TEST(FrameParams, TheLargestTypeIsThatOfTheBusLayout)
{
  auto five = node_with({{"command.type", 32}, {"command.length", 3}, {"id_shift", 5}});
  EXPECT_THROW(frame_param(RequiredParams(*five, "odrive"), "command", 9), std::invalid_argument);
  auto six = node_with({{"command.type", 32}, {"command.length", 3}, {"id_shift", 6}});
  EXPECT_EQ(frame_param(RequiredParams(*six, "odrive"), "command", 9).type, 32);
}

TEST(FrameParams, ADepthAndATimeoutHaveNoDefault)
{
  auto node = node_with({{"state_depth", 100}, {"guard.after", 0.15}});
  const RequiredParams required(*node, "odrive");
  EXPECT_NO_THROW(required.depth("state_depth"));
  EXPECT_DOUBLE_EQ(required.seconds("guard.after"), 0.15);
  EXPECT_THROW(required.depth("command_depth"), std::invalid_argument);
  EXPECT_THROW(required.seconds("guard.tick"), std::invalid_argument);
}

TEST(FrameParams, AnUnsetParameterStopsTheNodeWithItsNameAndFile)
{
  auto node = node_with({{"id_shift", 5}, {"command.type", 20}});  // no length
  const RequiredParams required(*node, "odrive");
  try {
    frame_param(required, "command", 9);
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    const std::string text = error.what();
    EXPECT_NE(text.find("command.length"), std::string::npos);
    EXPECT_NE(text.find("configs/can/boards.yaml (class odrive)"), std::string::npos);
  }
}

TEST(FrameParams, AFieldOutsideTheFrameStopsTheNode)
{
  auto node = node_with(
    {{"a.offset", 1}, {"a.type", "uint8"}, {"a.scale", 1.0}, {"b.offset", 2}, {"b.type", "uint8"},
      {"b.scale", 1.0}});
  const RequiredParams required(*node, "odrive");
  const FrameSpec frame{9, 18, 2};
  EXPECT_NO_THROW(command_field(required, "a", frame));
  try {
    command_field(required, "b", frame);
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("b.offset"), std::string::npos);
  }
}

TEST(FrameParams, ACanMessageCarriesTheAddressAndOnlyTheLengthOfTheFrame)
{
  OutFrame frame{{9, 18, 3}, codec::Data{1, 2, 3, 4, 5, 6, 7, 8}};
  const auto msg = can_message(frame, rclcpp::Time(5, 0));
  EXPECT_EQ(msg->node_id, 9);
  EXPECT_EQ(msg->type, 18);
  EXPECT_EQ(msg->length, 3);
  EXPECT_EQ(msg->data[2], 3);
  EXPECT_EQ(msg->data[3], 0);  // beyond the length, nothing is copied
  EXPECT_EQ(msg->header.stamp.sec, 5);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
