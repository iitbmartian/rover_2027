// The frame settings every motor board node reads: they have no default (the directions, the depths
// and the limits of the bus included), so each test sets what it reads, and the settings that stop
// the node name their parameter.
#include <gtest/gtest.h>

#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/frame_params.hpp"
#include "rover_actuators/shared/required_params.hpp"
#include "rover_actuators/stm32_blackpill/motor_pair/motor_pair_shape.hpp"

using namespace rover_actuators;  // NOLINT

namespace
{

std::shared_ptr<rclcpp::Node> node_with(std::initializer_list<rclcpp::Parameter> values = {})
{
  return std::make_shared<rclcpp::Node>(
    "frame_params",
    rclcpp::NodeOptions().parameter_overrides(std::vector<rclcpp::Parameter>(values)));
}

// The settings of the wrist's motor vel_l that configs/can/boards.yaml (class wrist) gives.
std::vector<rclcpp::Parameter> motor_values()
{
  return {{"command.vel_l.direction.offset", 0}, {"command.vel_l.direction.type", "uint8"},
    {"command.vel_l.direction.scale", 1.0}, {"command.vel_l.pwm.offset", 1},
    {"command.vel_l.pwm.type", "uint8"}, {"command.vel_l.pwm.scale", 1.0}};
}

// The node of motor vel_l, with its direction (directions.yaml) and what else a test adds.
std::shared_ptr<rclcpp::Node> motor_node(
  std::initializer_list<rclcpp::Parameter> more = {}, bool with_invert = true, bool invert = false)
{
  auto values = motor_values();
  if (with_invert) {
    values.emplace_back("vel_l.invert", invert);
  }
  values.insert(values.end(), more.begin(), more.end());
  return std::make_shared<rclcpp::Node>(
    "frame_params", rclcpp::NodeOptions().parameter_overrides(values));
}

}  // namespace

TEST(FrameParams, AFrameTakesItsTypeAndLengthFromTheSettings)
{
  auto node = node_with({{"command.type", 20}, {"command.length", 3}, {"id_shift", 5}});
  const RequiredParams required(*node, "wrist");
  const auto frame = frame_param(required, "command", 9);
  EXPECT_EQ(frame.node_id, 9);
  EXPECT_EQ(frame.type, 20);
  EXPECT_EQ(frame.length, 3);
}

TEST(FrameParams, TheLargestTypeIsThatOfTheBusLayout)
{
  auto five = node_with({{"command.type", 32}, {"command.length", 3}, {"id_shift", 5}});
  EXPECT_THROW(frame_param(RequiredParams(*five, "wrist"), "command", 9), std::invalid_argument);
  auto six = node_with({{"command.type", 32}, {"command.length", 3}, {"id_shift", 6}});
  EXPECT_EQ(frame_param(RequiredParams(*six, "wrist"), "command", 9).type, 32);
}

TEST(FrameParams, ASingleBoardTakesItsNodeIdFromTheBusLayout)
{
  auto five = node_with({{"device", "wrist"}, {"node_id", 64}, {"id_shift", 5}});
  EXPECT_THROW(single_board(RequiredParams(*five, "wrist")), std::invalid_argument);
  auto fits = node_with({{"device", "wrist"}, {"node_id", 63}, {"id_shift", 5}});
  const auto boards = single_board(RequiredParams(*fits, "wrist"));
  ASSERT_EQ(boards.size(), 1u);
  EXPECT_EQ(boards[0].node_id, 63);
  EXPECT_EQ(boards[0].name, "wrist");
}

TEST(FrameParams, ADepthAndATimeoutHaveNoDefault)
{
  auto node = node_with({{"state_depth", 100}, {"guard.after", 0.15}});
  const RequiredParams required(*node, "wrist");
  EXPECT_NO_THROW(required.depth("state_depth"));
  EXPECT_DOUBLE_EQ(required.seconds("guard.after"), 0.15);
  EXPECT_THROW(required.depth("command_depth"), std::invalid_argument);
  EXPECT_THROW(required.seconds("guard.tick"), std::invalid_argument);
}

TEST(FrameParams, AnUnsetParameterStopsTheNodeWithItsNameAndFile)
{
  auto node = node_with({{"id_shift", 5}, {"command.type", 20}});  // no length
  const RequiredParams required(*node, "wrist");
  try {
    frame_param(required, "command", 9);
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    const std::string text = error.what();
    EXPECT_NE(text.find("command.length"), std::string::npos);
    EXPECT_NE(text.find("configs/can/boards.yaml (class wrist)"), std::string::npos);
  }
}

TEST(FrameParams, AFieldOutsideTheFrameStopsTheNode)
{
  auto node = node_with(
    {{"a.offset", 1}, {"a.type", "uint8"}, {"a.scale", 1.0}, {"b.offset", 2}, {"b.type", "uint8"},
      {"b.scale", 1.0}});
  const RequiredParams required(*node, "wrist");
  const FrameSpec frame{9, 18, 2};
  EXPECT_NO_THROW(command_field(required, "a", frame));
  try {
    command_field(required, "b", frame);
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("b.offset"), std::string::npos);
  }
}

TEST(FrameParams, InvertTurnsTheDirectionOfAMotorOver)
{
  const FrameSpec frame{9, 18, 4};
  auto plain = motor_node();
  const auto motor = motor_param(RequiredParams(*plain, "wrist"), "command.vel_l", frame);
  EXPECT_EQ(motor.positive_direction, 1);
  EXPECT_EQ(motor.direction.offset, 0);
  EXPECT_EQ(motor.pwm.offset, 1);
  auto inverted = motor_node({}, true, true);
  EXPECT_EQ(
    motor_param(RequiredParams(*inverted, "wrist"), "command.vel_l", frame).positive_direction, 0);
}

TEST(FrameParams, AMotorWithoutItsInvertStopsTheNodeAndNamesIt)
{
  auto node = motor_node({}, false);
  try {
    motor_param(RequiredParams(*node, "wrist"), "command.vel_l", {9, 18, 4});
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("parameter vel_l.invert is unset"), std::string::npos);
  }
}

TEST(FrameParams, TheOldDirectionSettingStopsTheNode)
{
  auto node = motor_node({{"command.vel_l.positive_direction", 1}});
  EXPECT_THROW(
    motor_param(RequiredParams(*node, "wrist"), "command.vel_l", {9, 18, 4}),
    std::invalid_argument);
}

TEST(FrameParams, SwapMotorsExchangesTheBytesOfTheTwoMotors)
{
  const FrameSpec frame{9, 18, 4};
  auto node = node_with({{"swap_motors", true}});
  MotorPairLayout layout{frame, {{0, codec::Type::kUint8}, {1, codec::Type::kUint8}, 1},
    {{2, codec::Type::kUint8}, {3, codec::Type::kUint8}, 1}, 255};
  swap_motors_param(RequiredParams(*node, "wrist"), layout);
  EXPECT_EQ(layout.first.direction.offset, 2);
  EXPECT_EQ(layout.first.pwm.offset, 3);
  EXPECT_EQ(layout.second.direction.offset, 0);
  EXPECT_EQ(layout.second.pwm.offset, 1);
}

TEST(FrameParams, SwapMotorsHasNoDefault)
{
  const FrameSpec frame{9, 18, 4};
  auto node = node_with();
  MotorPairLayout layout{frame, {}, {}, 255};
  EXPECT_THROW(swap_motors_param(RequiredParams(*node, "wrist"), layout), std::invalid_argument);
}

TEST(FrameParams, PwmMaxHasToFitThePwmField)
{
  const std::vector<MotorFields> motors{
    MotorFields{{0, codec::Type::kUint8}, {1, codec::Type::kUint8}, 1}};
  const auto pwm_max = [&motors](std::initializer_list<rclcpp::Parameter> values) {
      auto node = node_with(values);
      return pwm_max_param(RequiredParams(*node, "wrist"), "command", motors);
    };
  EXPECT_EQ(pwm_max({{"command.pwm_max", 100}}), 100);
  EXPECT_THROW(pwm_max({{"command.pwm_max", 300}}), std::invalid_argument);
  EXPECT_THROW(pwm_max({}), std::invalid_argument);  // no default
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
