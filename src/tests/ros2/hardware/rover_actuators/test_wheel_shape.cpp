// The wheel shape of the generic board node: one JointState of eight duties becomes a motors frame for
// each of four boards, a silent board is held back, an e-stop gives zero duty to all.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_actuators/shared/board_sender.hpp"
#include "rover_actuators/stm32_blackpill/wheel/wheel_shape.hpp"
#include "rover_msgs/msg/board_health.hpp"
#include "rover_msgs/msg/can_health.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

using namespace std::chrono_literals;
using rover_actuators::BoardSender;
using rover_actuators::Frames;
using rover_actuators::RequiredParams;
using rover_actuators::WheelShape;
using rover_msgs::msg::BoardHealth;
using rover_msgs::msg::CanHealth;
using sensor_msgs::msg::JointState;

namespace
{

// The wheel settings that configs/can/classes/wheel.yaml, configs/can/nodes.yaml and wheels.yaml
// give. `without` leaves one of the settings out, as a file that lacks it does.
rclcpp::NodeOptions options(double period = 0.1, const std::string & without = "")
{
  auto given = rclcpp::NodeOptions();
  if (without != "health_timeout") {
    given.append_parameter_override("health_timeout", 2.0);
  }
  if (without != "command_timeout") {
    given.append_parameter_override("command_timeout", 0.5);
  }
  if (without != "id_shift") {
    given.append_parameter_override("id_shift", 5);
  }
  return given
         .append_parameter_override("tx_depth", 1)
         .append_parameter_override("node_id.fr", 1)
         .append_parameter_override("node_id.fl", 2)
         .append_parameter_override("node_id.br", 3)
         .append_parameter_override("node_id.bl", 4)
         .append_parameter_override("motors.type", 9)
         .append_parameter_override("motors.length", 5)
         .append_parameter_override("motors.drive.offset", 0)
         .append_parameter_override("motors.drive.type", "int16")
         .append_parameter_override("motors.drive.scale", 0.001)
         .append_parameter_override("motors.steer.offset", 2)
         .append_parameter_override("motors.steer.type", "int16")
         .append_parameter_override("motors.steer.scale", 0.001)
         .append_parameter_override("motors.sequence.offset", 4)
         .append_parameter_override("motors.sequence.type", "uint8")
         .append_parameter_override("motors.sequence.scale", 1.0)
         .append_parameter_override("heartbeat.period", period)
         .append_parameter_override("heartbeat.type", 2)
         .append_parameter_override("heartbeat.length", 2)
         .append_parameter_override("heartbeat.value_max", 252)
         .append_parameter_override("heartbeat.first.offset", 0)
         .append_parameter_override("heartbeat.first.type", "uint8")
         .append_parameter_override("heartbeat.first.scale", 1.0)
         .append_parameter_override("heartbeat.second.offset", 1)
         .append_parameter_override("heartbeat.second.type", "uint8")
         .append_parameter_override("heartbeat.second.scale", 1.0);
}

// The node, its boards and the shape, in the order the generic node builds them.
struct Wheels
{
  explicit Wheels(double period = 0.1, const std::string & without = "")
  : node(std::make_shared<rclcpp::Node>("wheels", options(period, without))),
    required(*node, "wheel"),
    link(*node, required, WheelShape::boards(required)),
    shape(required, link) {}

  std::shared_ptr<rclcpp::Node> node;
  RequiredParams required;
  BoardSender link;
  WheelShape shape;
};

// Duty of fr, fl, br, bl: drive 0.1 to 0.4, steer -0.5, 0.6, -0.7, 0.8, as joints in the order of
// hw/drive/duty.
JointState command(double scale = 1.0)
{
  JointState msg;
  const std::vector<std::string> wheels{"fr", "fl", "br", "bl"};
  const std::vector<double> drive{0.1, 0.2, 0.3, 0.4};
  const std::vector<double> steer{-0.5, 0.6, -0.7, 0.8};
  for (std::size_t i = 0; i < wheels.size(); ++i) {
    msg.name.push_back(wheels[i] + "_drive");
    msg.effort.push_back(drive[i] * scale);
    msg.name.push_back(wheels[i] + "_steer");
    msg.effort.push_back(steer[i] * scale);
  }
  return msg;
}

std::vector<uint8_t> bytes(const rover_actuators::BoardFrame & sent)
{
  return std::vector<uint8_t>(sent.frame.data.begin(), sent.frame.data.begin() + 5);
}

// Reports the state of a board and spins until the shape holds it back, or no longer does.
bool held_after_report(Wheels & wheels, const std::string & board, uint8_t state, bool held)
{
  auto publisher = wheels.node->create_publisher<CanHealth>(
    "can/health", rclcpp::QoS(1).reliable().transient_local());
  CanHealth report;
  BoardHealth one;
  one.name = board;
  one.state = state;
  report.boards.push_back(one);
  publisher->publish(report);
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (std::chrono::steady_clock::now() < end) {
    rclcpp::spin_some(wheels.node);
    if ((wheels.shape.frames(command())->size() == 3) == held) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(WheelShape, TheBoardsAreTheFourWheelsInTheOrderOfTheDuty)
{
  Wheels wheels;
  EXPECT_EQ(wheels.link.boards(), 4u);
  EXPECT_EQ(wheels.link.node_id(0), 1);
  EXPECT_EQ(wheels.link.node_id(3), 4);
}

TEST(WheelShape, OneCommandIsOneMotorsFrameForEveryBoardWithItsOwnSequence)
{
  Wheels wheels;
  const auto first = wheels.shape.frames(command());
  ASSERT_TRUE(first);
  ASSERT_EQ(first->size(), 4u);
  const std::vector<std::vector<uint8_t>> expected{
    {100, 0, 0x0c, 0xfe, 1}, {200, 0, 0x58, 0x02, 1}, {0x2c, 0x01, 0x44, 0xfd, 1},
    {0x90, 0x01, 0x20, 0x03, 1}};
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ((*first)[i].board, i);
    EXPECT_EQ(static_cast<std::size_t>((*first)[i].frame.spec.node_id), i + 1);
    EXPECT_EQ((*first)[i].frame.spec.type, 9);
    EXPECT_EQ((*first)[i].frame.spec.length, 5);
    EXPECT_EQ(bytes((*first)[i]), expected[i]);
  }
  const auto second = wheels.shape.frames(command());
  ASSERT_EQ(second->size(), 4u);
  EXPECT_EQ(bytes((*second)[2])[4], 2);
}

TEST(WheelShape, ACommandWithAWrongValueIsRefusedWhole)
{
  Wheels wheels;
  auto too_big = command();
  too_big.effort[7] = 1.5;
  EXPECT_FALSE(wheels.shape.frames(too_big));
  EXPECT_NE(wheels.shape.describe(too_big).find("bl_steer"), std::string::npos);
  auto missing = command();
  missing.name.pop_back();
  missing.effort.pop_back();
  EXPECT_FALSE(wheels.shape.frames(missing));
  EXPECT_FALSE(wheels.shape.frames(JointState()));
  // refused commands used no sequence number
  EXPECT_EQ(bytes((*wheels.shape.frames(command()))[0])[4], 1);
}

TEST(WheelShape, OnlyACommandOfEightZerosIsAStopCommand)
{
  Wheels wheels;
  EXPECT_TRUE(wheels.shape.zero(command(0.0)));
  EXPECT_FALSE(wheels.shape.zero(command()));
  EXPECT_FALSE(wheels.shape.zero(JointState()));  // an empty command is no zero
}

TEST(WheelShape, AnEstopGivesEveryBoardZeroDutyAndTheNextSequence)
{
  Wheels wheels;
  wheels.shape.frames(command());  // sequence 1
  const Frames stopped = wheels.shape.stop();
  ASSERT_EQ(stopped.size(), 4u);
  for (const auto & sent : stopped) {
    EXPECT_EQ(bytes(sent), (std::vector<uint8_t>{0, 0, 0, 0, 2}));
  }
}

TEST(WheelShape, ABoardThatDoesNotAnswerIsSentNoDutyUntilItAnswersAgain)
{
  Wheels wheels;
  ASSERT_TRUE(held_after_report(wheels, "fl", BoardHealth::LOST, true));
  const auto frames = wheels.shape.frames(command());
  ASSERT_EQ(frames->size(), 3u);
  EXPECT_EQ((*frames)[1].board, 2u);  // fl is skipped: fr, br, bl are sent
  EXPECT_GE(wheels.link.counts(1).refused.load(), 1u);
  EXPECT_EQ(wheels.link.counts(0).refused.load(), 0u);
  const auto sequence = bytes((*frames)[0])[4];
  ASSERT_TRUE(held_after_report(wheels, "fl", BoardHealth::HEALTHY, false));
  EXPECT_GT(bytes((*wheels.shape.frames(command()))[0])[4], sequence);
}

TEST(WheelShape, AStopIsSentToABoardThatIsHeldBack)
{
  Wheels wheels;
  ASSERT_TRUE(held_after_report(wheels, "br", BoardHealth::STOPPED, true));
  EXPECT_EQ(wheels.shape.stop().size(), 4u);
}

TEST(WheelShape, ANodeWithoutAHeartbeatPeriodStopsWithItsName)
{
  try {
    Wheels wheels(0.0);
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("heartbeat.period"), std::string::npos);
  }
}

TEST(WheelShape, ASettingThatIsLeftOutStopsTheNodeWithItsName)
{
  for (const std::string name : {"health_timeout", "command_timeout", "id_shift"}) {
    try {
      Wheels wheels(0.1, name);
      FAIL() << "no exception without " << name;
    } catch (const std::invalid_argument & error) {
      EXPECT_NE(std::string(error.what()).find("parameter " + name + " is unset"),
        std::string::npos)
        << name;
    }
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
