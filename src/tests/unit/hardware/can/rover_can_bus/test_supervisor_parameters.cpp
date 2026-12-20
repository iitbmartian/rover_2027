// SupervisorParameters: every value comes from the installed parameter files, and a value that is
// not set stops with its name and its file.
#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/can_supervisor/supervisor_parameters.hpp"
#include "rover_can_bus/can_tools/config_files.hpp"
#include "rover_can_bus/can_tools/tool_parameters.hpp"

namespace
{

using rover_can_bus::ConfigFiles;
using rover_can_bus::ToolParameters;
using rover_can_bus::supervisor::SupervisorParameters;

class SupervisorParametersTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(SupervisorParametersTest, the_installed_files_give_the_buses_the_boards_and_the_settings)
{
  const ToolParameters tool(ConfigFiles::installed());
  rclcpp::NodeOptions options;
  options.parameter_overrides(tool.parameters());
  rclcpp::Node node("supervisor_parameters_test", options);
  const SupervisorParameters parameters(node, true);
  const auto & settings = parameters.settings();
  ASSERT_FALSE(settings.watches.empty());
  EXPECT_FALSE(settings.watches.front().boards.empty());
  EXPECT_FALSE(settings.watches.front().control_service.empty());
  EXPECT_FALSE(settings.board_data.classes.empty());
  EXPECT_FALSE(settings.board_data.devices.empty());
  EXPECT_FALSE(settings.status_topic.empty());
  EXPECT_GT(settings.period, 0.0);
  EXPECT_GT(settings.restart_delay, 0.0);
}

TEST_F(SupervisorParametersTest, a_tool_leaves_the_board_classes_alone)
{
  const ToolParameters tool(ConfigFiles::installed());
  rclcpp::NodeOptions options;
  options.parameter_overrides(tool.parameters());
  rclcpp::Node node("supervisor_parameters_tool_test", options);
  const SupervisorParameters parameters(node, false);
  EXPECT_TRUE(parameters.settings().board_data.classes.empty());
  EXPECT_FALSE(parameters.settings().watches.empty());
}

TEST_F(SupervisorParametersTest, a_parameter_that_is_not_set_is_named_with_its_file)
{
  rclcpp::Node node("supervisor_parameters_unset_test");
  try {
    const SupervisorParameters parameters(node, false);
    FAIL() << "no error";
  } catch (const std::invalid_argument & error) {
    EXPECT_EQ(
      std::string(error.what()),
      "parameter buses is not set; it belongs in configs/can/supervisor.yaml");
  }
}

TEST_F(SupervisorParametersTest, a_live_value_is_taken_into_the_settings)
{
  const ToolParameters tool(ConfigFiles::installed());
  rclcpp::NodeOptions options;
  options.parameter_overrides(tool.parameters());
  rclcpp::Node node("supervisor_parameters_live_test", options);
  SupervisorParameters parameters(node, false);
  EXPECT_TRUE(parameters.update("period", rclcpp::ParameterValue(0.25)));
  EXPECT_EQ(parameters.settings().period, 0.25);
  EXPECT_TRUE(parameters.update("recover", rclcpp::ParameterValue(false)));
  EXPECT_FALSE(parameters.settings().keeper.recover);
  EXPECT_FALSE(parameters.update("status_topic", rclcpp::ParameterValue(std::string("x"))));
}

}  // namespace
