// The CAN values of a board node come from its parameters alone: a layout is read as given, and a
// value that is missing stops the node with a message that names it.
#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_sensors/shared/frame_params.hpp"

using rover_sensors::RequiredParameters;
namespace codec = rover_can::codec;

namespace
{

rclcpp::Node::SharedPtr node_with(const char * name, const std::vector<rclcpp::Parameter> & values)
{
  return std::make_shared<rclcpp::Node>(name, rclcpp::NodeOptions().parameter_overrides(values));
}

std::vector<rclcpp::Parameter> feedback()
{
  return {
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
    RequiredParameters(*node).message(name, {"quad_1", "quad_2"});
  } catch (const std::invalid_argument & error) {
    return error.what();
  }
  return "";
}

}  // namespace

TEST(RequiredParameters, ALayoutIsReadAsGiven)
{
  auto node = node_with("layout", feedback());
  const auto message = RequiredParameters(*node).message("feedback", {"quad_1", "quad_2"});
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

TEST(RequiredParameters, AMissingValueIsNamed)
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
    EXPECT_NE(error_of(node, "feedback").find("parameter " + missing + " is unset"),
      std::string::npos) << missing;
  }
}

TEST(RequiredParameters, AFieldOutsideItsFrameIsRefused)
{
  std::vector<rclcpp::Parameter> given;
  for (const auto & parameter : feedback()) {
    const bool length = parameter.get_name() == "feedback.length";  // quad_2 ends at byte 4
    given.push_back(length ? rclcpp::Parameter("feedback.length", 3) : parameter);
  }
  auto node = node_with("short", given);
  EXPECT_NE(error_of(node, "feedback").find("feedback.quad_2.offset"), std::string::npos);
}

TEST(RequiredParameters, AnOptionalValueIsOnlyReadWhenGiven)
{
  auto node = node_with("optional", {rclcpp::Parameter("a.invalid", -32768)});
  const RequiredParameters required(*node);
  EXPECT_EQ(required.optional_integer("a.invalid"), -32768);
  EXPECT_FALSE(required.optional_integer("b.invalid"));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
