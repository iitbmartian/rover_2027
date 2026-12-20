// CommandMaker: the values of a run go into the command message as typed, with no sign or scale.
// An ODrive axis is first asked into closed loop at zero speed, and told its control mode again
// every mode_resend_period, as the Python Bench did.
#include <gtest/gtest.h>

#include <cmath>

#include "rover_bench/commands/command_maker.hpp"

namespace
{

using rover_bench::AxisNumbers;
using rover_bench::CommandMaker;
using rover_msgs::msg::OdriveBoardCommand;
using rover_msgs::msg::Stm32BoardCommand;
using rover_msgs::msg::Stm32ServoBoardCommand;

// configs/arm/boards.yaml: closed loop 8, velocity mode 2, passthrough 1; resend 1 s, retry 0.5 s,
// status older than 0.5 s unknown.
AxisNumbers numbers()
{
  return AxisNumbers{8, 2, 1, 1.0, 0.5, 0.5};
}

TEST(CommandMaker, Stm32DutiesGoOutAsTyped)
{
  CommandMaker<Stm32BoardCommand> maker;
  const auto command = maker.make({{"motor1", -0.3}, {"motor2", 0.25}}, 0.0);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->motor1.duty, -0.3);
  EXPECT_EQ(command->motor2.duty, 0.25);
}

// Duty 0, not NaN: the board node refuses a NaN beside a duty that is not zero.
TEST(CommandMaker, Stm32MotorNotGivenGetsDutyZero)
{
  CommandMaker<Stm32BoardCommand> maker;
  const auto command = maker.make({{"motor2", 0.1}}, 0.0);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->motor1.duty, 0.0);
  EXPECT_EQ(command->motor2.duty, 0.1);
}

TEST(CommandMaker, AServoBoardSendsTheDutyAndThePositionAsTyped)
{
  CommandMaker<Stm32ServoBoardCommand> maker;
  const auto command = maker.make({{"motor1", 0.4}, {"servo", 0.75}}, 0.0);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->motor1.duty, 0.4);
  EXPECT_EQ(command->servo, 0.75);
}

TEST(CommandMaker, AServoNotGivenIsNoneSoItHolds)
{
  CommandMaker<Stm32ServoBoardCommand> maker;
  const auto command = maker.make({{"motor1", 0.0}}, 0.0);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->motor1.duty, 0.0);
  EXPECT_EQ(command->servo, -1.0);
}

TEST(CommandMaker, AnAxisNotInClosedLoopIsAskedForItAtZeroSpeed)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  const auto command = maker.make({{"input_velocity", 0.2}}, 0.0);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->requested_state, 8);
  EXPECT_EQ(command->control_mode, 2);
  EXPECT_EQ(command->input_mode, 1);
  EXPECT_EQ(command->input_velocity, 0.0);
}

TEST(CommandMaker, TheStartIsRepeatedOnlyAfterTheRetryPeriod)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  EXPECT_TRUE(maker.make({{"input_velocity", 0.2}}, 0.0).has_value());
  EXPECT_FALSE(maker.make({{"input_velocity", 0.2}}, 0.2).has_value());
  EXPECT_TRUE(maker.make({{"input_velocity", 0.2}}, 0.5).has_value());
}

TEST(CommandMaker, AZeroSpeedNeverStartsAnAxis)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  EXPECT_FALSE(maker.make({{"input_velocity", 0.0}}, 0.0).has_value());
}

TEST(CommandMaker, InClosedLoopTheSpeedGoesOutAsTypedWithTheModeOncePerPeriod)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  maker.heard_state(8, 1.0);
  auto command = maker.make({{"input_velocity", -0.2}}, 1.0);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->input_velocity, -0.2);
  EXPECT_EQ(command->requested_state, -1);
  EXPECT_EQ(command->control_mode, 2);
  EXPECT_EQ(command->input_mode, 1);
  maker.heard_state(8, 1.1);
  command = maker.make({{"input_velocity", -0.2}}, 1.1);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->control_mode, -1);
  EXPECT_EQ(command->input_mode, -1);
  maker.heard_state(8, 2.0);
  EXPECT_EQ(maker.make({{"input_velocity", -0.2}}, 2.0)->control_mode, 2);
}

TEST(CommandMaker, AZeroSpeedInClosedLoopIsSent)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  maker.heard_state(8, 0.0);
  const auto command = maker.make({{"input_velocity", 0.0}}, 0.0);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->input_velocity, 0.0);
}

TEST(CommandMaker, AnOldAxisStateIsUnknownSoTheAxisIsAskedAgain)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  maker.heard_state(8, 1.0);
  const auto command = maker.make({{"input_velocity", 0.2}}, 1.6);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->requested_state, 8);
  EXPECT_EQ(command->input_velocity, 0.0);
}

TEST(CommandMaker, TheModeIsToldAgainOnceTheAxisIsBackInClosedLoop)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  maker.heard_state(8, 1.0);
  maker.make({{"input_velocity", 0.2}}, 1.0);
  maker.heard_state(1, 1.1);
  maker.make({{"input_velocity", 0.2}}, 1.1);
  maker.heard_state(8, 1.2);
  EXPECT_EQ(maker.make({{"input_velocity", 0.2}}, 1.2)->control_mode, 2);
}

}  // namespace
