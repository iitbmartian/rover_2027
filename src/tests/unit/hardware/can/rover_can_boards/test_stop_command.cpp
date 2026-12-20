// StopCommand: what a mux sends to its board while the brake is engaged.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rover_can_boards/mux/stop_command.hpp"
#include "rover_can_boards/odrive/odrive_fields.hpp"
#include "rover_can_boards/stm32/stm32_fields.hpp"
#include "rover_can_boards/stm32/stm32_servo_fields.hpp"

namespace
{

using rover_can_boards::OdriveFields;
using rover_can_boards::Stm32Fields;
using rover_can_boards::Stm32ServoFields;
using rover_can_boards::StopCommand;
using rover_msgs::msg::OdriveBoardCommand;
using rover_msgs::msg::Stm32BoardCommand;
using rover_msgs::msg::Stm32ServoBoardCommand;

constexpr double kNone = std::numeric_limits<double>::quiet_NaN();

// A command that sets nothing.
OdriveBoardCommand axis()
{
  OdriveBoardCommand command;
  command.requested_state = command.control_mode = command.input_mode = -1;
  command.input_velocity = command.input_position = kNone;
  return command;
}

OdriveBoardCommand position(double value)
{
  OdriveBoardCommand command = axis();
  command.input_position = value;
  return command;
}

OdriveBoardCommand rest()
{
  OdriveBoardCommand command = axis();
  command.requested_state = OdriveFields::kIdleState;
  return command;
}

OdriveBoardCommand velocity(double value)
{
  OdriveBoardCommand command = axis();
  command.input_velocity = value;
  return command;
}

TEST(StopCommand, AnStm32BoardIsAlwaysToldDutyZero)
{
  const StopCommand<Stm32BoardCommand> stop;
  const auto command = stop.due();
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->motor1.duty, 0.0);
  EXPECT_EQ(command->motor2.duty, 0.0);
  EXPECT_TRUE(Stm32Fields::is_zero(*command));
}

TEST(StopCommand, AServoBoardIsToldDutyZeroAndNoServoPosition)
{
  const StopCommand<Stm32ServoBoardCommand> stop;
  const auto command = stop.due();
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->motor1.duty, 0.0);
  EXPECT_LT(command->servo, 0.0);  // the servo holds where it is
  EXPECT_TRUE(Stm32ServoFields::is_zero(*command));
}

TEST(StopCommand, AnAxisThatGotNoVelocityIsToldNothing)
{
  const StopCommand<OdriveBoardCommand> stop;
  EXPECT_FALSE(stop.due().has_value());
}

TEST(StopCommand, AnAxisInVelocityIsToldVelocityZeroAndNothingElse)
{
  StopCommand<OdriveBoardCommand> stop;
  stop.sent(velocity(3.0));
  const auto command = stop.due();
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->input_velocity, 0.0);
  EXPECT_EQ(command->requested_state, -1);
  EXPECT_EQ(command->control_mode, -1);
  EXPECT_EQ(command->input_mode, -1);
  EXPECT_TRUE(OdriveFields::is_zero(*command));
}

TEST(StopCommand, AModeAfterTheVelocityTakesTheStopAway)
{
  OdriveBoardCommand mode = axis();
  mode.control_mode = 3;
  mode.input_mode = 1;
  StopCommand<OdriveBoardCommand> stop;
  stop.sent(velocity(3.0));
  stop.sent(mode);
  EXPECT_FALSE(stop.due().has_value());
}

TEST(StopCommand, AModeTogetherWithAVelocityKeepsTheStopDue)
{
  StopCommand<OdriveBoardCommand> stop;
  OdriveBoardCommand command = velocity(0.5);
  command.control_mode = 2;
  command.input_mode = 1;
  stop.sent(command);
  EXPECT_TRUE(stop.due().has_value());
}

TEST(StopCommand, AnAxisInPositionIsToldTheVelocityModeWithVelocityZero)
{
  StopCommand<OdriveBoardCommand> stop;
  stop.sent(position(4.0));
  const auto command = stop.due();
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->control_mode, 2);
  EXPECT_EQ(command->input_mode, 1);
  EXPECT_EQ(command->input_velocity, 0.0);
  EXPECT_FALSE(OdriveFields::has_position(*command));
  EXPECT_TRUE(OdriveFields::is_zero(*command));
}

TEST(StopCommand, AnAxisAtRestIsToldNothing)
{
  StopCommand<OdriveBoardCommand> stop;
  stop.sent(position(4.0));
  stop.sent(rest());
  EXPECT_FALSE(stop.due().has_value());
}

TEST(StopCommand, RestIsAZeroAndAPositionIsNone)
{
  EXPECT_TRUE(OdriveFields::is_zero(rest()));
  EXPECT_TRUE(OdriveFields::is_rest(rest()));
  EXPECT_FALSE(OdriveFields::is_zero(position(0.0)));
  EXPECT_FALSE(OdriveFields::is_zero(axis()));
  EXPECT_FALSE(Stm32Fields::is_rest(Stm32BoardCommand()));
}

}  // namespace
