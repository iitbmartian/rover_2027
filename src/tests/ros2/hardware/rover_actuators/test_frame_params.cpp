// The frame settings every motor board node reads: what they give by default, from a file, and the
// settings that stop the node with the name of the parameter.
#include <gtest/gtest.h>

#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/arm/motor_pair_params.hpp"
#include "rover_actuators/shared/frame_params.hpp"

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
  auto node = node_with({{"command.type", 20}, {"command.length", 3}});
  const auto frame = frame_param(*node, "command", 9, 18, 4);
  EXPECT_EQ(frame.node_id, 9);
  EXPECT_EQ(frame.type, 20);
  EXPECT_EQ(frame.length, 3);
  EXPECT_EQ(frame_param(*node_with(), "command", 9, 18, 4).length, 4);  // the default
}

TEST(FrameParams, AFieldOutsideTheFrameStopsTheNode)
{
  auto node = node_with();
  const FrameSpec frame{9, 18, 2};
  EXPECT_NO_THROW(command_field(*node, "a", frame, 1, "uint8"));
  try {
    command_field(*node, "b", frame, 2, "uint8");
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("b.offset"), std::string::npos);
  }
}

TEST(FrameParams, InvertTurnsTheDirectionOfAMotorOver)
{
  const FrameSpec frame{9, 18, 4};
  auto plain = node_with();
  const auto motor = motor_param(*plain, "command.vel_l", frame, 0, 1, false);
  EXPECT_EQ(motor.positive_direction, 1);
  EXPECT_EQ(motor.direction.offset, 0);
  EXPECT_EQ(motor.pwm.offset, 1);
  auto inverted = node_with({{"vel_l.invert", true}});
  EXPECT_EQ(motor_param(*inverted, "command.vel_l", frame, 0, 1, false).positive_direction, 0);
}

TEST(FrameParams, TheOldDirectionSettingStopsTheNode)
{
  auto node = node_with({{"command.vel_l.positive_direction", 1}});
  EXPECT_THROW(motor_param(*node, "command.vel_l", {9, 18, 4}, 0, 1, false), std::invalid_argument);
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
  EXPECT_EQ(pwm_max_param(*node_with(), "command", motors), 255);
  EXPECT_EQ(pwm_max_param(*node_with({{"command.pwm_max", 100}}), "command", motors), 100);
  EXPECT_THROW(
    pwm_max_param(*node_with({{"command.pwm_max", 300}}), "command", motors),
    std::invalid_argument);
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
