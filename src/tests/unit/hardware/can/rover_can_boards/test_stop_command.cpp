// StopCommand: what a mux sends to its board while the brake is engaged.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "rover_can_boards/mux/stop_command.hpp"
#include "rover_can_boards/odrive/odrive_fields.hpp"
#include "rover_can_boards/stm32/stm32_fields.hpp"

namespace
{

using rover_can_boards::OdriveFields;
using rover_can_boards::Stm32Fields;
using rover_can_boards::StopCommand;
using rover_msgs::msg::OdriveAxisCommand;
using rover_msgs::msg::Stm32BoardCommand;

constexpr double kNone = std::numeric_limits<double>::quiet_NaN();

// A command that sets nothing.
OdriveAxisCommand axis()
{
  OdriveAxisCommand command;
  command.estop = false;
  command.requested_state = command.control_mode = command.input_mode = -1;
  command.input_position = command.velocity_feedforward = command.input_velocity = kNone;
  return command;
}

OdriveAxisCommand velocity(double value)
{
  OdriveAxisCommand command = axis();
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

TEST(StopCommand, AnAxisThatGotNoVelocityIsToldNothing)
{
  const StopCommand<OdriveAxisCommand> stop;
  EXPECT_FALSE(stop.due().has_value());
}

TEST(StopCommand, AnAxisInVelocityIsToldVelocityZeroAndNothingElse)
{
  StopCommand<OdriveAxisCommand> stop;
  stop.sent(velocity(3.0));
  const auto command = stop.due();
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->input_velocity, 0.0);
  EXPECT_FALSE(command->estop);
  EXPECT_EQ(command->requested_state, -1);
  EXPECT_EQ(command->control_mode, -1);
  EXPECT_EQ(command->input_mode, -1);
  EXPECT_TRUE(std::isnan(command->input_position));
  EXPECT_TRUE(OdriveFields::is_zero(*command));
}

TEST(StopCommand, APositionAModeOrAnEstopAfterTheVelocityTakesTheStopAway)
{
  OdriveAxisCommand position = axis();
  position.input_position = 1.0;
  OdriveAxisCommand mode = axis();
  mode.control_mode = 3;
  mode.input_mode = 1;
  OdriveAxisCommand estop = axis();
  estop.estop = true;
  for (const OdriveAxisCommand & command : {position, mode, estop}) {
    StopCommand<OdriveAxisCommand> stop;
    stop.sent(velocity(3.0));
    stop.sent(command);
    EXPECT_FALSE(stop.due().has_value());
  }
}

TEST(StopCommand, AModeTogetherWithAVelocityKeepsTheStopDue)
{
  StopCommand<OdriveAxisCommand> stop;
  OdriveAxisCommand command = velocity(0.5);
  command.control_mode = 2;
  command.input_mode = 1;
  stop.sent(command);
  EXPECT_TRUE(stop.due().has_value());
}

}  // namespace
