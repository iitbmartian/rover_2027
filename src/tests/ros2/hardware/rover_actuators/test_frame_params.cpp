// The frame settings every motor board node reads: they have no default, so each test sets what it
// reads, and the settings that stop the node name their parameter.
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

// The settings of the wrist's motor vel_l that configs/can/classes/wrist.yaml gives.
std::vector<rclcpp::Parameter> motor_values()
{
  return {{"command.vel_l.direction.offset", 0}, {"command.vel_l.direction.type", "uint8"},
    {"command.vel_l.direction.scale", 1.0}, {"command.vel_l.pwm.offset", 1},
    {"command.vel_l.pwm.type", "uint8"}, {"command.vel_l.pwm.scale", 1.0}};
}

std::shared_ptr<rclcpp::Node> motor_node(std::initializer_list<rclcpp::Parameter> more = {})
{
  auto values = motor_values();
  values.insert(values.end(), more.begin(), more.end());
  return std::make_shared<rclcpp::Node>(
    "frame_params", rclcpp::NodeOptions().parameter_overrides(values));
}

}  // namespace

TEST(FrameParams, AFrameTakesItsTypeAndLengthFromTheSettings)
{
  auto node = node_with({{"command.type", 20}, {"command.length", 3}});
  const RequiredParams required(*node, "wrist");
  const auto frame = frame_param(required, "command", 9);
  EXPECT_EQ(frame.node_id, 9);
  EXPECT_EQ(frame.type, 20);
  EXPECT_EQ(frame.length, 3);
}

TEST(FrameParams, AnUnsetParameterStopsTheNodeWithItsNameAndFile)
{
  auto node = node_with({{"command.type", 20}});  // no length
  const RequiredParams required(*node, "wrist");
  try {
    frame_param(required, "command", 9);
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    const std::string text = error.what();
    EXPECT_NE(text.find("command.length"), std::string::npos);
    EXPECT_NE(text.find("configs/can/classes/wrist.yaml"), std::string::npos);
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
  const auto motor = motor_param(RequiredParams(*plain, "wrist"), "command.vel_l", frame, false);
  EXPECT_EQ(motor.positive_direction, 1);
  EXPECT_EQ(motor.direction.offset, 0);
  EXPECT_EQ(motor.pwm.offset, 1);
  auto inverted = motor_node({{"vel_l.invert", true}});
  EXPECT_EQ(
    motor_param(RequiredParams(*inverted, "wrist"), "command.vel_l", frame, false)
    .positive_direction, 0);
}

TEST(FrameParams, TheOldDirectionSettingStopsTheNode)
{
  auto node = motor_node({{"command.vel_l.positive_direction", 1}});
  EXPECT_THROW(
    motor_param(RequiredParams(*node, "wrist"), "command.vel_l", {9, 18, 4}, false),
    std::invalid_argument);
}

TEST(FrameParams, SwapMotorsExchangesTheBytesOfTheTwoMotors)
{
  const FrameSpec frame{9, 18, 4};
  auto node = node_with({{"swap_motors", true}});
  MotorPairLayout layout{frame, {{0, Type::kUint8}, {1, Type::kUint8}, 1},
    {{2, Type::kUint8}, {3, Type::kUint8}, 1}, 255};
  swap_motors_param(*node, layout);
  EXPECT_EQ(layout.first.direction.offset, 2);
  EXPECT_EQ(layout.first.pwm.offset, 3);
  EXPECT_EQ(layout.second.direction.offset, 0);
  EXPECT_EQ(layout.second.pwm.offset, 1);
}

TEST(FrameParams, PwmMaxHasToFitThePwmField)
{
  const std::vector<MotorFields> motors{MotorFields{{0, Type::kUint8}, {1, Type::kUint8}, 1}};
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
  OutFrame frame{{9, 18, 3}, Data{1, 2, 3, 4, 5, 6, 7, 8}};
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
