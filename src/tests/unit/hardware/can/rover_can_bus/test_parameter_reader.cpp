// ParameterReader: a value that is not set is named with its file, an optional one reads as empty.
#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/parameters/parameter_reader.hpp"

namespace
{

using rover_can_bus::ParameterReader;

class ParameterReaderTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(ParameterReaderTest, a_value_that_is_set_is_read_and_its_name_is_kept)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("wait", 1.5)});
  rclcpp::Node node("parameter_reader_set_test", options);
  ParameterReader reader(node);
  EXPECT_EQ(reader.required<double>("wait", "s", "supervisor.yaml"), 1.5);
  EXPECT_EQ(reader.names(), std::vector<std::string>{"wait"});
  reader.forget();
  EXPECT_TRUE(reader.names().empty());
  EXPECT_EQ(reader.required<double>("wait", "s", "supervisor.yaml"), 1.5);  // read again
}

TEST_F(ParameterReaderTest, a_value_that_is_not_set_is_named_with_its_file)
{
  rclcpp::Node node("parameter_reader_unset_test");
  ParameterReader reader(node);
  try {
    reader.required<double>("wait", "s", "supervisor.yaml");
    FAIL() << "no error";
  } catch (const std::invalid_argument & error) {
    EXPECT_EQ(
      std::string(error.what()),
      "parameter wait is not set; it belongs in configs/can/supervisor.yaml");
  }
}

TEST_F(ParameterReaderTest, a_file_in_a_folder_is_named_from_configs)
{
  const rover_can_bus::ParameterNotSet error("tick_period", "bench/boards.yaml");
  EXPECT_STREQ(
    error.what(), "parameter tick_period is not set; it belongs in configs/bench/boards.yaml");
}

TEST_F(ParameterReaderTest, an_optional_value_is_empty_until_it_is_set)
{
  rclcpp::Node node("parameter_reader_optional_test");
  ParameterReader reader(node);
  EXPECT_FALSE(reader.optional<int64_t>("count", "how many").has_value());
  node.set_parameter(rclcpp::Parameter("count", int64_t{3}));
  EXPECT_EQ(reader.optional<int64_t>("count", "how many"), std::optional<int64_t>(3));
}

TEST_F(ParameterReaderTest, a_node_given_by_its_parameters_interface_is_read_the_same)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("wait", 1.5)});
  rclcpp::Node node("parameter_reader_interface_test", options);
  ParameterReader reader(node.get_node_parameters_interface());
  EXPECT_EQ(reader.required<double>("wait", "s", "supervisor.yaml"), 1.5);
  EXPECT_THROW(
    reader.required<double>("other", "s", "supervisor.yaml"), rover_can_bus::ParameterNotSet);
  EXPECT_FALSE(reader.optional<int64_t>("count", "how many").has_value());
}

}  // namespace
