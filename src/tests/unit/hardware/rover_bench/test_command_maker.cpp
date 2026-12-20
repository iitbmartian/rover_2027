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
  EXPECT_EQ(maker.make({{"input_velocity", 0.2}}, 0.0)->requested_state, 8);
  EXPECT_EQ(maker.make({{"input_velocity", 0.2}}, 0.2)->requested_state, -1);  // not repeated
  EXPECT_EQ(maker.make({{"input_velocity", 0.2}}, 0.5)->requested_state, 8);
}

// Between two requests, and while it stands still, a command that sets nothing goes out every
// tick: the mux holds the board for bench_hold after each command, and the retry period is as long.
void expect_sets_nothing(const OdriveBoardCommand & command)
{
  EXPECT_EQ(command.requested_state, -1);
  EXPECT_EQ(command.control_mode, -1);
  EXPECT_EQ(command.input_mode, -1);
  EXPECT_TRUE(std::isnan(command.input_velocity));
  EXPECT_TRUE(std::isnan(command.input_position));
}

TEST(CommandMaker, BetweenTwoRequestsACommandThatSetsNothingKeepsTheHold)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  maker.make({{"input_velocity", 0.2}}, 0.0);
  for (const double now : {0.02, 0.1, 0.3, 0.48}) {
    const auto command = maker.make({{"input_velocity", 0.2}}, now);
    ASSERT_TRUE(command.has_value());
    expect_sets_nothing(*command);
  }
}

TEST(CommandMaker, AZeroSpeedNeverStartsAnAxis)
{
  CommandMaker<OdriveBoardCommand> maker(numbers());
  const auto command = maker.make({{"input_velocity", 0.0}}, 0.0);
  ASSERT_TRUE(command.has_value());
  expect_sets_nothing(*command);  // no request for closed loop, only the hold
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
