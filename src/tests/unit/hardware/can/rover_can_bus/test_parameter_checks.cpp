// ParameterChecks: the check of a topic name, and check_set on the values a node starts with.
#include <gtest/gtest.h>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_bus/parameters/parameter_checks.hpp"

namespace
{

using rclcpp::ParameterValue;
using rover_can_bus::ParameterChecks;
using rover_can_bus::ParameterEntry;
using rover_can_bus::ParameterKind;

TEST(ParameterChecks, ATopicNameIsTaken)
{
  const auto check = ParameterChecks::topic_name("topic");
  for (const char * good : {"safety/brake", "/hw/fr/command", "~/dump", "can_bus_can0/dump"}) {
    EXPECT_EQ(check(ParameterValue(std::string(good))), "") << good;
  }
}

TEST(ParameterChecks, ANameThatIsNoTopicIsRefusedWithTheParameter)
{
  const auto check = ParameterChecks::topic_name("topic");
  for (const char * wrong : {"", "a//b", "a/", "1a", "a b", "a-b", "hw/{board}/command"}) {
    EXPECT_EQ(check(ParameterValue(std::string(wrong))).rfind("topic: ", 0), 0u) << wrong;
  }
  EXPECT_EQ(check(ParameterValue(int64_t{3})), "topic: is not text");
}

class CheckSet : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(CheckSet, TheFirstValueThatIsRefusedStopsTheNodeWithItsReason)
{
  rclcpp::Node node("check_set_test");
  node.declare_parameter<double>("hold", 0.5);
  node.declare_parameter<double>("period", -1.0);
  const std::vector<ParameterEntry> good = {
    {"hold", ParameterKind::kLive, ParameterChecks::above_zero("hold")},
    {"unset", ParameterKind::kLive, ParameterChecks::above_zero("unset")}};  // not declared
  EXPECT_NO_THROW(ParameterChecks::check_set(*node.get_node_parameters_interface(), good));
  auto wrong = good;
  wrong.push_back({"period", ParameterKind::kLive, ParameterChecks::above_zero("period")});
  try {
    ParameterChecks::check_set(*node.get_node_parameters_interface(), wrong);
    FAIL() << "no error";
  } catch (const std::invalid_argument & error) {
    EXPECT_EQ(std::string(error.what()).rfind("period: ", 0), 0u) << error.what();
  }
}

}  // namespace
