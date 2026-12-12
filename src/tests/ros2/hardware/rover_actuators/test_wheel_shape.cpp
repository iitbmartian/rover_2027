// The wheel shape of the board node of one wheel (fr): the duty of its two joints becomes a motors
// frame, a missing or bad joint is refused, a silent board is held back, a brake gives zero duty.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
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
         .append_parameter_override("device", "fr")
         .append_parameter_override("node_id", 1)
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

// The node, its board and the shape, in the order ShapeActuator builds them.
struct Wheels
{
  explicit Wheels(double period = 0.1, const std::string & without = "")
  : Wheels(options(period, without)) {}

  explicit Wheels(const rclcpp::NodeOptions & given)
  : node(std::make_shared<rclcpp::Node>("wheels", given)),
    required(*node, "wheel"),
    link(*node, required, WheelShape::boards(required)),
    shape(required, link) {}

  std::shared_ptr<rclcpp::Node> node;
  RequiredParams required;
  BoardSender link;
  WheelShape shape;
};

// Duty of fr, fl, br, bl: drive 0.1 to 0.4, steer -0.5, 0.6, -0.7, 0.8, as joints in the order of
// drive_actuator; the node of fr takes fr_drive and fr_steer.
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

// The command of drive_actuator for fr alone: its two joints.
JointState fr_command(double drive = 0.1, double steer = -0.5)
{
  JointState msg;
  msg.name = {"fr_drive", "fr_steer"};
  msg.effort = {drive, steer};
  return msg;
}

std::vector<uint8_t> bytes(const rover_actuators::BoardFrame & sent)
{
  return std::vector<uint8_t>(sent.frame.data.begin(), sent.frame.data.begin() + 5);
}

// Reports the state of a board and spins until the shape holds fr back, or no longer does.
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
    if (wheels.shape.frames(fr_command())->empty() == held) {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(WheelShape, TheBoardIsTheDeviceWithItsNodeId)
{
  Wheels wheels;
  EXPECT_EQ(wheels.link.boards(), 1u);
  EXPECT_EQ(wheels.link.name(), "fr");
  EXPECT_EQ(wheels.link.node_id(), 1);
}

TEST(WheelShape, ItsTwoJointsBecomeOneMotorsFrameWithTheNextSequence)
{
  Wheels wheels;
  const auto first = wheels.shape.frames(fr_command());
  ASSERT_TRUE(first);
  ASSERT_EQ(first->size(), 1u);
  EXPECT_EQ((*first)[0].board, 0u);
  EXPECT_EQ((*first)[0].frame.spec.node_id, 1);
  EXPECT_EQ((*first)[0].frame.spec.type, 9);
  EXPECT_EQ((*first)[0].frame.spec.length, 5);
  EXPECT_EQ(bytes((*first)[0]), (std::vector<uint8_t>{100, 0, 0x0c, 0xfe, 1}));
  // a message with all eight joints: only fr's are read
  const auto second = wheels.shape.frames(command());
  ASSERT_EQ(second->size(), 1u);
  EXPECT_EQ(bytes((*second)[0]), (std::vector<uint8_t>{100, 0, 0x0c, 0xfe, 2}));
}

TEST(WheelShape, AnInvertedMotorIsSentTheOppositeDuty)
{
  Wheels drive(options().append_parameter_override("drive.invert", true));
  // drive 0.1 becomes -0.1 (-100), steer -0.5 stays (-500)
  EXPECT_EQ(
    bytes((*drive.shape.frames(fr_command()))[0]),
    (std::vector<uint8_t>{0x9c, 0xff, 0x0c, 0xfe, 1}));
  Wheels both(
    options().append_parameter_override("drive.invert", true)
    .append_parameter_override("steer.invert", true));
  // and steer -0.5 becomes 0.5 (500)
  EXPECT_EQ(
    bytes((*both.shape.frames(fr_command()))[0]),
    (std::vector<uint8_t>{0x9c, 0xff, 0xf4, 0x01, 1}));
}

TEST(WheelShape, AMissingOrNotFiniteJointIsRefused)
{
  Wheels wheels;
  auto too_big = fr_command(0.1, 1.5);
  EXPECT_FALSE(wheels.shape.frames(too_big));
  EXPECT_NE(wheels.shape.describe(too_big).find("fr_steer"), std::string::npos);
  EXPECT_FALSE(wheels.shape.frames(fr_command(std::nan(""), 0.0)));
  EXPECT_FALSE(wheels.shape.frames(fr_command(INFINITY, 0.0)));
  auto missing = fr_command();
  missing.name.pop_back();
  missing.effort.pop_back();
  EXPECT_FALSE(wheels.shape.frames(missing));
  EXPECT_NE(wheels.shape.describe(missing).find("no duty for fr_steer"), std::string::npos);
  EXPECT_FALSE(wheels.shape.frames(JointState()));
  // a bad value of another wheel is not this board's business
  auto other_bad = command();
  other_bad.effort[7] = std::nan("");
  EXPECT_TRUE(wheels.shape.frames(other_bad));
  // refused commands used no sequence number
  EXPECT_EQ(bytes((*wheels.shape.frames(fr_command()))[0])[4], 2);
}

TEST(WheelShape, OnlyBothDutiesZeroIsAStopCommand)
{
  Wheels wheels;
  EXPECT_TRUE(wheels.shape.zero(fr_command(0.0, 0.0)));
  EXPECT_FALSE(wheels.shape.zero(fr_command(0.0, 0.1)));
  EXPECT_FALSE(wheels.shape.zero(JointState()));  // an empty command is no zero
}

TEST(WheelShape, ABrakeGivesZeroDutyAndTheNextSequence)
{
  Wheels wheels;
  wheels.shape.frames(fr_command());  // sequence 1
  const Frames stopped = wheels.shape.stop();
  ASSERT_EQ(stopped.size(), 1u);
  EXPECT_EQ(bytes(stopped[0]), (std::vector<uint8_t>{0, 0, 0, 0, 2}));
}

TEST(WheelShape, ASilentBoardIsSentNoDutyUntilItAnswersAgain)
{
  Wheels wheels;
  ASSERT_TRUE(held_after_report(wheels, "fr", BoardHealth::LOST, true));
  EXPECT_GE(wheels.link.counts().refused.load(), 1u);
  ASSERT_TRUE(held_after_report(wheels, "fr", BoardHealth::HEALTHY, false));
  // the sequence stood still while it was held
  EXPECT_EQ(bytes((*wheels.shape.frames(fr_command()))[0])[4], 2);
}

TEST(WheelShape, AnotherSilentBoardDoesNotHoldThisOne)
{
  Wheels wheels;
  ASSERT_TRUE(held_after_report(wheels, "fl", BoardHealth::LOST, false));
  EXPECT_EQ(wheels.link.counts().refused.load(), 0u);
}

TEST(WheelShape, AStopIsSentToABoardThatIsHeldBack)
{
  Wheels wheels;
  ASSERT_TRUE(held_after_report(wheels, "fr", BoardHealth::STOPPED, true));
  EXPECT_EQ(wheels.shape.stop().size(), 1u);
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
