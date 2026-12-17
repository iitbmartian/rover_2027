// The CAN values of a board node come from its parameters alone: a layout is read as given, and a
// value that is missing stops the node with a message that names it. The reader is the one of the
// actuator nodes, so one class is tested here and in rover_actuators.
#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_sensors/shared/frame_params.hpp"

using rover_sensors::RequiredParams;
namespace codec = rover_can_bus::codec;

// The sensor nodes and the actuator nodes read their parameters with one class.
static_assert(std::is_same_v<RequiredParams, rover_actuators::RequiredParams>);

namespace
{

rclcpp::Node::SharedPtr node_with(const char * name, const std::vector<rclcpp::Parameter> & values)
{
  return std::make_shared<rclcpp::Node>(name, rclcpp::NodeOptions().parameter_overrides(values));
}

std::vector<rclcpp::Parameter> feedback()
{
  return {
    rclcpp::Parameter("id_shift", 5),  // the largest frame type follows it
    rclcpp::Parameter("feedback.type", 2),
    rclcpp::Parameter("feedback.length", 4),
    rclcpp::Parameter("feedback.quad_1.offset", 0),
    rclcpp::Parameter("feedback.quad_1.type", "uint16"),
    rclcpp::Parameter("feedback.quad_1.scale", 1.0),
    rclcpp::Parameter("feedback.quad_2.offset", 2),
    rclcpp::Parameter("feedback.quad_2.type", "int16"),
    rclcpp::Parameter("feedback.quad_2.scale", 0.5),
    rclcpp::Parameter("feedback.quad_2.mask", 255)};
}

std::string error_of(const rclcpp::Node::SharedPtr & node, const std::string & name)
{
  try {
    RequiredParams(*node, "wrist").message(name, {"quad_1", "quad_2"});
  } catch (const std::invalid_argument & error) {
    return error.what();
  }
  return "";
}

}  // namespace

TEST(RequiredParams, ALayoutIsReadAsGiven)
{
  auto node = node_with("layout", feedback());
  const auto message = RequiredParams(*node, "wrist").message("feedback", {"quad_1", "quad_2"});
  EXPECT_EQ(message.type, 2);
  EXPECT_EQ(message.length, 4);
  ASSERT_EQ(message.fields.size(), 2u);
  EXPECT_EQ(message.fields[0].type, codec::Type::kUint16);
  EXPECT_EQ(message.fields[0].mask, 0xFFFFFFFFu);  // none given: every bit
  EXPECT_EQ(message.fields[1].offset, 2);
  EXPECT_EQ(message.fields[1].type, codec::Type::kInt16);
  EXPECT_DOUBLE_EQ(message.fields[1].scale, 0.5);
  EXPECT_EQ(message.fields[1].mask, 0xFFu);
}

TEST(RequiredParams, AMissingValueIsNamedWithItsFile)
{
  for (const std::string missing :
    {"feedback.type", "feedback.length", "feedback.quad_1.offset", "feedback.quad_1.type",
      "feedback.quad_1.scale"})
  {
    std::vector<rclcpp::Parameter> given;
    for (const auto & parameter : feedback()) {
      if (parameter.get_name() != missing) {
        given.push_back(parameter);
      }
    }
    auto node = node_with("missing", given);
    const std::string error = error_of(node, "feedback");
    EXPECT_NE(error.find("parameter " + missing + " is unset"), std::string::npos) << missing;
    EXPECT_NE(error.find("configs/can/boards.yaml (class wrist)"), std::string::npos) << missing;
  }
}

TEST(RequiredParams, AFieldOutsideItsFrameIsRefused)
{
  std::vector<rclcpp::Parameter> given;
  for (const auto & parameter : feedback()) {
    const bool length = parameter.get_name() == "feedback.length";  // quad_2 ends at byte 4
    given.push_back(length ? rclcpp::Parameter("feedback.length", 3) : parameter);
  }
  auto node = node_with("short", given);
  EXPECT_NE(error_of(node, "feedback").find("feedback.quad_2.offset"), std::string::npos);
}

TEST(RequiredParams, AnOptionalValueIsOnlyReadWhenGiven)
{
  auto node = node_with("optional", {rclcpp::Parameter("a.invalid", -32768)});
  const RequiredParams required(*node, "wrist");
  EXPECT_EQ(required.optional_integer("a.invalid"), -32768);
  EXPECT_FALSE(required.optional_integer("b.invalid"));
}

TEST(RequiredParams, ANodeThatDoesNotKnowItsClassYetStillNamesTheValue)
{
  auto node = node_with("classless", {});
  try {
    RequiredParams(*node, "").value<std::string>("class");
    FAIL() << "no exception";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("parameter class is unset"), std::string::npos);
  }
}

TEST(RequiredParams, TheLargestTypeAndNodeIdFollowIdShift)
{
  auto node = node_with("shifted", {rclcpp::Parameter("id_shift", 6)});
  const RequiredParams required(*node, "wrist");
  EXPECT_EQ(required.type_max(), 63);
  EXPECT_EQ(required.node_id_max(), 31);
  auto standard = node_with("standard", {rclcpp::Parameter("id_shift", 5)});
  const RequiredParams usual(*standard, "wrist");  // read once, however often it is asked
  EXPECT_EQ(usual.type_max(), 31);
  EXPECT_EQ(usual.node_id_max(), 63);
}

// A reader and a codec of one node each hold a RequiredParams: the second reads what the first
// declared.
TEST(RequiredParams, ASecondInstanceOfOneNodeReadsTheDeclaredIdShift)
{
  auto node = node_with("twice", {rclcpp::Parameter("id_shift", 5)});
  const RequiredParams first(*node, "wheel");
  const RequiredParams second(*node, "wheel");
  EXPECT_EQ(first.type_max(), 31);
  EXPECT_NO_THROW(second.type_max());
  EXPECT_EQ(second.node_id_max(), 63);
}

TEST(RequiredParams, AMissingIdShiftIsNamed)
{
  auto node = node_with("noshift", {});
  EXPECT_THROW(RequiredParams(*node, "wrist").type_max(), std::invalid_argument);
  auto zero = node_with("zeroshift", {rclcpp::Parameter("id_shift", 0)});
  EXPECT_THROW(RequiredParams(*zero, "wrist").node_id_max(), std::invalid_argument);
}

// What codec::reading takes as its limit: the widest type of the message.
TEST(LargestReading, FollowsTheTypesOfTheFields)
{
  using rover_sensors::largest_reading;
  codec::Message wrist{2, 8, {{0, codec::Type::kUint16}, {2, codec::Type::kUint16}}};
  EXPECT_EQ(largest_reading(wrist), 65535);
  codec::Message narrow{2, 5, {{0, codec::Type::kUint8}, {1, codec::Type::kUint8}}};
  EXPECT_EQ(largest_reading(narrow), 255);
  codec::Message mixed{2, 5, {{0, codec::Type::kUint8}, {1, codec::Type::kInt16}}};
  EXPECT_EQ(largest_reading(mixed), 32767);
  codec::Message wide{2, 4, {{0, codec::Type::kUint32}}};
  EXPECT_EQ(largest_reading(wide), 2147483647);
  EXPECT_EQ(largest_reading(codec::Message{}), 0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
