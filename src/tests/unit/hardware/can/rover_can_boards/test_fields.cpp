// Stm32Fields and OdriveFields: every message field is reachable by name and an unknown name is
// refused.
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "rover_can_boards/odrive/odrive_fields.hpp"
#include "rover_can_boards/stm32/stm32_fields.hpp"

namespace
{

using rover_can_boards::OdriveFields;
using rover_can_boards::Stm32Fields;

TEST(Stm32Fields, ABlankStateHasNanFloatsAndMinusOneIntegers)
{
  const auto state = Stm32Fields::blank_state();
  EXPECT_TRUE(std::isnan(state.motor1.angle));
  EXPECT_TRUE(std::isnan(state.motor2.angle_range));
  EXPECT_TRUE(std::isnan(state.motor2.velocity));
  EXPECT_TRUE(std::isnan(state.motor1.current));
  EXPECT_EQ(state.motor1.limit1, -1);
  EXPECT_EQ(state.motor2.limit2, -1);
  EXPECT_EQ(state.sensors.magnetic_encoder_status, -1);
  EXPECT_EQ(state.sensors.imu_ok, -1);
  EXPECT_EQ(state.sensors.i2c_errors, -1);
  for (const auto * motor : {&state.motor1, &state.motor2}) {
    EXPECT_TRUE(std::isnan(motor->board_time));
    EXPECT_TRUE(std::isnan(motor->board_time_range));
    EXPECT_TRUE(std::isnan(motor->encoder));
    EXPECT_TRUE(std::isnan(motor->encoder_range));
    EXPECT_TRUE(std::isnan(motor->magnet));
    EXPECT_TRUE(std::isnan(motor->magnet_range));
    EXPECT_TRUE(std::isnan(motor->rate));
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
  EXPECT_EQ(state.motor1.angle, 1.0);
  EXPECT_EQ(state.motor1.angle_range, 1.0);
  EXPECT_EQ(state.motor2.velocity, 1.0);
  EXPECT_EQ(state.motor2.current, 1.0);
  EXPECT_EQ(state.motor1.limit1, 1);
  EXPECT_EQ(state.motor2.limit2, 1);
  EXPECT_EQ(state.sensors.magnetic_encoder_status, 1);
  EXPECT_EQ(state.sensors.imu_status, 1);
  EXPECT_EQ(state.sensors.imu_ok, 1);
  EXPECT_EQ(state.sensors.i2c_errors, 1);
  EXPECT_EQ(state.motor1.stamp.sec, 7);
  EXPECT_EQ(state.sensors.stamp.sec, 7);
  EXPECT_EQ(state.motor1.board_time, 1.0);
  EXPECT_EQ(state.motor1.board_time_range, 1.0);
  EXPECT_EQ(state.motor2.encoder, 1.0);
  EXPECT_EQ(state.motor2.encoder_range, 1.0);
  EXPECT_EQ(state.motor1.magnet, 1.0);
  EXPECT_EQ(state.motor2.magnet_range, 1.0);
  EXPECT_EQ(state.motor1.rate, 1.0);
}

TEST(Stm32Fields, TheSensorFieldsAreNamedPerMotorAndKeepTheirNan)
{
  auto state = Stm32Fields::blank_state();
  EXPECT_TRUE(Stm32Fields::set_state(state, "motor2.magnet", 1024.0, {}));
  EXPECT_EQ(state.motor2.magnet, 1024.0);
  EXPECT_TRUE(std::isnan(state.motor1.magnet));
  Stm32Fields::set_state(state, "motor2.magnet", std::nan(""), {});
  EXPECT_TRUE(std::isnan(state.motor2.magnet));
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
  for (const char * name : {"motor3.angle", "motor1.duty", "motor1.", "angle", "sensors.x", ""}) {
    EXPECT_FALSE(Stm32Fields::set_state(state, name, 1.0, {})) << name;
  }
  EXPECT_TRUE(std::isnan(state.motor1.angle));
}

TEST(Stm32Fields, EveryCommandFieldIsReadByNameAndNotSetIsEmpty)
{
  Stm32Fields::Command command;
  command.motor1.duty = 0.25;
  command.motor2.duty = std::nan("");
  command.request_check = true;
  EXPECT_EQ(Stm32Fields::command_value(command, "motor1.duty"), 0.25);
  EXPECT_FALSE(Stm32Fields::command_value(command, "motor2.duty").has_value());
  EXPECT_EQ(Stm32Fields::command_value(command, "request_check"), 1.0);
  command.request_check = false;
  EXPECT_FALSE(Stm32Fields::command_value(command, "request_check").has_value());
  EXPECT_FALSE(Stm32Fields::command_value(command, "motor3.duty").has_value());
  for (const std::string & name : Stm32Fields::command_names()) {
    EXPECT_NE(name, "");
  }
}

TEST(Stm32Fields, TheLabelNamesTheBoardTheFrameAndTheStamp)
{
  auto state = Stm32Fields::blank_state();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 9;
  Stm32Fields::label(state, "fr", "sensors", stamp);
  EXPECT_EQ(state.board, "fr");
  EXPECT_EQ(state.frame, "sensors");
  EXPECT_EQ(state.header.stamp.sec, 9);
}

TEST(OdriveFields, ABlankStateHasMinusOneIntegersAndNanEstimates)
{
  const auto state = OdriveFields::blank_state();
  EXPECT_EQ(state.axis_error, -1);
  EXPECT_EQ(state.axis_state, -1);
  EXPECT_EQ(state.procedure_result, -1);
  EXPECT_TRUE(std::isnan(state.position_estimate));
  EXPECT_TRUE(std::isnan(state.velocity_estimate));
}

TEST(OdriveFields, EveryStateFieldCanBeSetByNameWithTheStampOfItsFrame)
{
  auto state = OdriveFields::blank_state();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 4;
  for (const std::string & name : OdriveFields::state_names()) {
    EXPECT_TRUE(OdriveFields::set_state(state, name, 8.0, stamp)) << name;
  }
  EXPECT_EQ(state.axis_error, 8);
  EXPECT_EQ(state.axis_state, 8);
  EXPECT_EQ(state.procedure_result, 8);
  EXPECT_EQ(state.position_estimate, 8.0);
  EXPECT_EQ(state.velocity_estimate, 8.0);
  EXPECT_EQ(state.status_stamp.sec, 4);
  EXPECT_EQ(state.estimates_stamp.sec, 4);
}

TEST(OdriveFields, AnUnknownStateNameIsRefused)
{
  auto state = OdriveFields::blank_state();
  EXPECT_FALSE(OdriveFields::set_state(state, "axis_status", 1.0, {}));
  EXPECT_FALSE(OdriveFields::set_state(state, "motor1.angle", 1.0, {}));
}

TEST(OdriveFields, EveryCommandFieldIsReadByNameAndNotSetIsEmpty)
{
  OdriveFields::Command command;
  command.estop = true;
  command.requested_state = 8;
  command.control_mode = 2;
  command.input_mode = 1;
  command.input_position = std::nan("");
  command.velocity_feedforward = 0.5;
  command.input_velocity = -2.0;
  EXPECT_EQ(OdriveFields::command_value(command, "estop"), 1.0);
  EXPECT_EQ(OdriveFields::command_value(command, "requested_state"), 8.0);
  EXPECT_EQ(OdriveFields::command_value(command, "control_mode"), 2.0);
  EXPECT_EQ(OdriveFields::command_value(command, "input_mode"), 1.0);
  EXPECT_FALSE(OdriveFields::command_value(command, "input_position").has_value());
  EXPECT_EQ(OdriveFields::command_value(command, "velocity_feedforward"), 0.5);
  EXPECT_EQ(OdriveFields::command_value(command, "input_velocity"), -2.0);
  command.estop = false;
  command.requested_state = -1;
  EXPECT_FALSE(OdriveFields::command_value(command, "estop").has_value());
  EXPECT_FALSE(OdriveFields::command_value(command, "requested_state").has_value());
  EXPECT_FALSE(OdriveFields::command_value(command, "nothing").has_value());
  EXPECT_EQ(OdriveFields::command_names().size(), 7u);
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

TEST(OdriveFields, AZeroCommandHasNoPositionAndNoVelocityOrTheEstop)
{
  OdriveFields::Command command;
  command.requested_state = -1;
  command.control_mode = -1;
  command.input_mode = -1;
  command.input_position = std::nan("");
  command.velocity_feedforward = std::nan("");
  command.input_velocity = 0.0;
  EXPECT_TRUE(OdriveFields::is_zero(command));
  command.input_velocity = 0.5;
  EXPECT_FALSE(OdriveFields::is_zero(command));
  command.input_velocity = std::nan("");
  EXPECT_FALSE(OdriveFields::is_zero(command));
  command.input_velocity = 0.0;
  command.input_position = 1.0;
  EXPECT_FALSE(OdriveFields::is_zero(command));
  command.estop = true;
  EXPECT_TRUE(OdriveFields::is_zero(command));
}

}  // namespace
