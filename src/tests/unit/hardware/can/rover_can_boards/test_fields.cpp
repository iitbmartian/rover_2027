// Stm32Fields and OdriveFields: every message field is reachable by name and an unknown name is
// refused.
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "rover_can_boards/odrive/odrive_fields.hpp"
#include "rover_can_boards/stm32/stm32_fields.hpp"
#include "rover_can_boards/stm32/stm32_servo_fields.hpp"

namespace
{

using rover_can_boards::OdriveFields;
using rover_can_boards::Stm32Fields;
using rover_can_boards::Stm32ServoFields;

TEST(Stm32Fields, ABlankStateHasNanFloatsAndMinusOneIntegers)
{
  const auto state = Stm32Fields::blank_state();
  EXPECT_TRUE(std::isnan(state.motor1.encoder.count));
  EXPECT_TRUE(std::isnan(state.motor2.encoder.range));
  EXPECT_TRUE(std::isnan(state.motor2.imu.gyro_rate));
  EXPECT_TRUE(std::isnan(state.motor1.current));
  EXPECT_EQ(state.motor1.limit1, -1);
  EXPECT_EQ(state.motor2.limit2, -1);
  for (const auto * motor : {&state.motor1, &state.motor2}) {
    EXPECT_TRUE(std::isnan(motor->board_time));
    EXPECT_TRUE(std::isnan(motor->board_time_range));
    EXPECT_TRUE(std::isnan(motor->encoder.count));
    EXPECT_TRUE(std::isnan(motor->encoder.range));
    EXPECT_TRUE(std::isnan(motor->magnetic_encoder.count));
    EXPECT_TRUE(std::isnan(motor->magnetic_encoder.range));
    EXPECT_TRUE(std::isnan(motor->imu.gyro_rate));
  }
}

TEST(Stm32Fields, EveryStateFieldCanBeSetByNameAndLandsInItsField)
{
  auto state = Stm32Fields::blank_state();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 7;
  for (const std::string & name : Stm32Fields::state_names()) {
    EXPECT_TRUE(Stm32Fields::set_state(state, name, 1.0, stamp)) << name;
  }
  EXPECT_EQ(state.motor1.encoder.count, 1.0);
  EXPECT_EQ(state.motor1.magnetic_encoder.range, 1.0);
  EXPECT_EQ(state.motor2.imu.gyro_rate, 1.0);
  EXPECT_EQ(state.motor2.current, 1.0);
  EXPECT_EQ(state.motor1.limit1, 1);
  EXPECT_EQ(state.motor2.limit2, 1);
  EXPECT_EQ(state.motor1.stamp.sec, 7);
  EXPECT_EQ(state.motor1.board_time, 1.0);
  EXPECT_EQ(state.motor1.board_time_range, 1.0);
  EXPECT_EQ(state.motor2.encoder.count, 1.0);
  EXPECT_EQ(state.motor2.encoder.range, 1.0);
  EXPECT_EQ(state.motor1.magnetic_encoder.count, 1.0);
  EXPECT_EQ(state.motor2.magnetic_encoder.range, 1.0);
  EXPECT_EQ(state.motor1.imu.gyro_rate, 1.0);
}

TEST(Stm32Fields, TheSensorFieldsAreNamedPerMotorAndKeepTheirNan)
{
  auto state = Stm32Fields::blank_state();
  EXPECT_TRUE(Stm32Fields::set_state(state, "motor2.magnetic_encoder", 1024.0, {}));
  EXPECT_EQ(state.motor2.magnetic_encoder.count, 1024.0);
  EXPECT_TRUE(std::isnan(state.motor1.magnetic_encoder.count));
  Stm32Fields::set_state(state, "motor2.magnetic_encoder", std::nan(""), {});
  EXPECT_TRUE(std::isnan(state.motor2.magnetic_encoder.count));
}

TEST(Stm32Fields, ASensorValueMovesTheStampButARangeDoesNot)
{
  auto state = Stm32Fields::blank_state();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 5;
  Stm32Fields::set_state(state, "motor1.encoder_range", 65536.0, stamp);
  EXPECT_EQ(state.motor1.stamp.sec, 0);
  Stm32Fields::set_state(state, "motor1.encoder", 12.0, stamp);
  EXPECT_EQ(state.motor1.stamp.sec, 5);
}

TEST(Stm32Fields, ALimitIsOneForAnyValueButZeroAndMinusOneForNan)
{
  auto state = Stm32Fields::blank_state();
  Stm32Fields::set_state(state, "motor1.limit1", 2.0, {});
  Stm32Fields::set_state(state, "motor1.limit2", 0.0, {});
  EXPECT_EQ(state.motor1.limit1, 1);
  EXPECT_EQ(state.motor1.limit2, 0);
  Stm32Fields::set_state(state, "motor1.limit1", std::nan(""), {});
  EXPECT_EQ(state.motor1.limit1, -1);
}

TEST(Stm32Fields, ALimitDoesNotMoveTheStampOfTheMotorsValues)
{
  auto state = Stm32Fields::blank_state();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 3;
  Stm32Fields::set_state(state, "motor1.limit1", 1.0, stamp);
  EXPECT_EQ(state.motor1.stamp.sec, 0);
}

TEST(Stm32Fields, AnUnknownStateNameIsRefusedAndChangesNothing)
{
  auto state = Stm32Fields::blank_state();
  for (const char * name : {"motor3.encoder", "motor1.duty", "motor1.", "angle", "sensors.x", ""}) {
    EXPECT_FALSE(Stm32Fields::set_state(state, name, 1.0, {})) << name;
  }
  EXPECT_TRUE(std::isnan(state.motor1.encoder.count));
}

TEST(Stm32Fields, EveryCommandFieldIsReadByNameAndNotSetIsEmpty)
{
  Stm32Fields::Command command;
  command.motor1.duty = 0.25;
  command.motor2.duty = std::nan("");
  EXPECT_EQ(Stm32Fields::command_value(command, "motor1.duty"), 0.25);
  EXPECT_FALSE(Stm32Fields::command_value(command, "motor2.duty").has_value());
  EXPECT_FALSE(Stm32Fields::command_value(command, "motor3.duty").has_value());
  for (const std::string & name : Stm32Fields::command_names()) {
    EXPECT_NE(name, "");
  }
}

TEST(Stm32Fields, TheLabelNamesTheBoardAndTheStamp)
{
  auto state = Stm32Fields::blank_state();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 9;
  Stm32Fields::label(state, "fr", stamp);
  EXPECT_EQ(state.board, "fr");
  EXPECT_EQ(state.header.stamp.sec, 9);
}

TEST(Stm32ServoFields, TheStateHasOneMotorAndRefusesTheSecond)
{
  auto state = Stm32ServoFields::blank_state();
  EXPECT_TRUE(std::isnan(state.motor1.encoder.count));
  EXPECT_EQ(state.motor1.limit1, -1);
  for (const std::string & name : Stm32ServoFields::state_names()) {
    EXPECT_TRUE(Stm32ServoFields::set_state(state, name, 1.0, {})) << name;
    EXPECT_EQ(name.compare(0, 7, "motor1."), 0) << name;
  }
  EXPECT_FALSE(Stm32ServoFields::set_state(state, "motor2.encoder", 1.0, {}));
  EXPECT_EQ(state.motor1.encoder.count, 1.0);
}

TEST(Stm32ServoFields, ASetServoPositionIsNoStopAndBelowZeroIsNone)
{
  Stm32ServoFields::Command command;
  EXPECT_LT(command.servo, 0.0);  // the default: none, the servo holds
  EXPECT_FALSE(Stm32ServoFields::command_value(command, "servo").has_value());
  command.motor1.duty = 0.0;
  EXPECT_TRUE(Stm32ServoFields::is_zero(command));
  command.servo = 0.0;
  EXPECT_EQ(Stm32ServoFields::command_value(command, "servo"), 0.0);
  EXPECT_FALSE(Stm32ServoFields::is_zero(command));
  command.servo = 0.4;
  command.motor1.duty = 0.25;
  EXPECT_EQ(Stm32ServoFields::command_value(command, "motor1.duty"), 0.25);
  EXPECT_FALSE(Stm32ServoFields::command_value(command, "motor2.duty").has_value());
}

TEST(OdriveFields, ABlankStateHasMinusOneIntegersAndNanFloats)
{
  const auto state = OdriveFields::blank_state();
  EXPECT_EQ(state.axis_error, -1);
  EXPECT_EQ(state.axis_state, -1);
  EXPECT_EQ(state.procedure_result, -1);
  EXPECT_TRUE(std::isnan(state.position_estimate));
  EXPECT_TRUE(std::isnan(state.velocity_estimate));
}

TEST(OdriveFields, EveryStateFieldCanBeSetByName)
{
  auto state = OdriveFields::blank_state();
  for (const std::string & name : OdriveFields::state_names()) {
    EXPECT_TRUE(OdriveFields::set_state(state, name, 8.0, {})) << name;
  }
  EXPECT_EQ(state.axis_error, 8);
  EXPECT_EQ(state.axis_state, 8);
  EXPECT_EQ(state.procedure_result, 8);
  EXPECT_EQ(state.position_estimate, 8.0);
  EXPECT_EQ(state.velocity_estimate, 8.0);
  EXPECT_EQ(OdriveFields::state_names().size(), 5u);
}

TEST(OdriveFields, OnlyAnEstimateMovesTheStampOfTheEstimates)
{
  auto state = OdriveFields::blank_state();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 5;
  OdriveFields::set_state(state, "axis_state", 8.0, stamp);
  EXPECT_EQ(state.estimate_stamp.sec, 0);
  OdriveFields::set_state(state, "position_estimate", 1.0, stamp);
  EXPECT_EQ(state.estimate_stamp.sec, 5);
}

TEST(OdriveFields, ALabelCarriesTheBoardAndTheStamp)
{
  auto state = OdriveFields::blank_state();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 4;
  OdriveFields::label(state, "shoulder", stamp);
  EXPECT_EQ(state.board, "shoulder");
  EXPECT_EQ(state.header.stamp.sec, 4);
}

TEST(OdriveFields, AnUnknownStateNameIsRefused)
{
  auto state = OdriveFields::blank_state();
  EXPECT_FALSE(OdriveFields::set_state(state, "axis_status", 1.0, {}));
  EXPECT_FALSE(OdriveFields::set_state(state, "torque_estimate", 1.0, {}));
}

TEST(OdriveFields, EveryCommandFieldIsReadByNameAndNotSetIsEmpty)
{
  OdriveFields::Command command;
  command.requested_state = 8;
  command.control_mode = 2;
  command.input_mode = 1;
  command.input_velocity = -2.0;
  EXPECT_EQ(OdriveFields::command_value(command, "requested_state"), 8.0);
  EXPECT_EQ(OdriveFields::command_value(command, "control_mode"), 2.0);
  EXPECT_EQ(OdriveFields::command_value(command, "input_mode"), 1.0);
  EXPECT_EQ(OdriveFields::command_value(command, "input_velocity"), -2.0);
  command.requested_state = -1;
  command.input_velocity = std::nan("");
  EXPECT_FALSE(OdriveFields::command_value(command, "requested_state").has_value());
  EXPECT_FALSE(OdriveFields::command_value(command, "input_velocity").has_value());
  EXPECT_FALSE(OdriveFields::command_value(command, "estop").has_value());
  EXPECT_EQ(OdriveFields::command_names().size(), 12u);
}

TEST(OdriveFields, APositionCountsOnlyWithoutAVelocity)
{
  OdriveFields::Command command;  // velocity and position are 0 by default
  EXPECT_FALSE(OdriveFields::has_position(command));
  EXPECT_FALSE(OdriveFields::command_value(command, "input_position").has_value());
  EXPECT_FALSE(OdriveFields::command_value(command, "velocity_feedforward").has_value());
  command.input_velocity = std::nan("");
  command.input_position = 1.5;
  command.velocity_feedforward = 0.5;
  EXPECT_EQ(OdriveFields::command_value(command, "input_position"), 1.5);
  EXPECT_EQ(OdriveFields::command_value(command, "velocity_feedforward"), 0.5);
  command.input_position = std::nan("");
  EXPECT_FALSE(OdriveFields::command_value(command, "velocity_feedforward").has_value());
}

TEST(OdriveFields, GainsLimitsAndTheErrorFlagAreEmptyUntilSet)
{
  OdriveFields::Command command;
  for (const char * name :
    {"pos_gain", "vel_gain", "vel_integrator_gain", "velocity_limit", "current_limit",
      "clear_errors"})
  {
    EXPECT_FALSE(OdriveFields::command_value(command, name).has_value()) << name;
  }
  command.pos_gain = 0.0;
  command.current_limit = 6.0;
  command.clear_errors = true;
  EXPECT_EQ(OdriveFields::command_value(command, "pos_gain"), 0.0);
  EXPECT_EQ(OdriveFields::command_value(command, "current_limit"), 6.0);
  EXPECT_EQ(OdriveFields::command_value(command, "clear_errors"), 1.0);
}

TEST(Stm32Fields, AZeroCommandSetsNoDutyOtherThanZero)
{
  Stm32Fields::Command command;
  command.motor1.duty = 0.0;
  command.motor2.duty = 0.0;
  EXPECT_TRUE(Stm32Fields::is_zero(command));
  command.motor2.duty = std::nan("");
  EXPECT_TRUE(Stm32Fields::is_zero(command));
  command.motor2.duty = -0.01;
  EXPECT_FALSE(Stm32Fields::is_zero(command));
  command.motor1.duty = std::nan("");
  command.motor2.duty = std::nan("");
  EXPECT_FALSE(Stm32Fields::is_zero(command));  // no duty at all is no zero
}

TEST(OdriveFields, AZeroCommandHasAVelocityOfZero)
{
  OdriveFields::Command command;
  command.requested_state = -1;
  command.control_mode = -1;
  command.input_mode = -1;
  command.input_velocity = 0.0;
  EXPECT_TRUE(OdriveFields::is_zero(command));
  command.input_velocity = 0.5;
  EXPECT_FALSE(OdriveFields::is_zero(command));
  command.input_velocity = std::nan("");
  EXPECT_FALSE(OdriveFields::is_zero(command));  // no velocity at all is no zero
}

TEST(OdriveFields, ACommandWithOnlyAStateOrAModeIsNoZeroCommand)
{
  OdriveFields::Command command;
  command.requested_state = 8;
  command.control_mode = -1;
  command.input_mode = -1;
  command.input_velocity = std::nan("");
  EXPECT_FALSE(OdriveFields::is_zero(command));
  command.requested_state = -1;
  command.control_mode = 2;
  command.input_mode = 1;
  EXPECT_FALSE(OdriveFields::is_zero(command));
  command.requested_state = 8;
  command.input_velocity = 0.0;
  EXPECT_TRUE(OdriveFields::is_zero(command));  // only the velocity counts
}

}  // namespace
