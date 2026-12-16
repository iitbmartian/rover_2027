// ControlArguments: the command line of can_control.
#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "rover_can_bus/can_control/control_arguments.hpp"

namespace
{

using rover_can_bus::ControlArguments;
using Words = std::vector<std::string>;

TEST(ControlArguments, an_action_alone_is_the_whole_stack)
{
  const auto arguments = ControlArguments::parse({"status"});
  EXPECT_EQ(arguments.action, "status");
  EXPECT_TRUE(arguments.boards.empty());
  EXPECT_TRUE(arguments.service.empty());
}

TEST(ControlArguments, boards_may_be_comma_lists_and_the_service_follows_them)
{
  const auto arguments = ControlArguments::parse(
    {"stop", "fr,fl", "wrist", "--service", "can/can1/control"});
  EXPECT_EQ(arguments.boards, (Words{"fr", "fl", "wrist"}));
  EXPECT_EQ(arguments.service, "can/can1/control");
}

TEST(ControlArguments, the_service_may_come_first_or_with_an_equals_sign)
{
  EXPECT_EQ(ControlArguments::parse({"--service", "a", "stop"}).service, "a");
  EXPECT_EQ(ControlArguments::parse({"stop", "--service=b"}).service, "b");
}

TEST(ControlArguments, an_empty_piece_of_a_list_is_left_out)
{
  EXPECT_EQ(ControlArguments::parse({"stop", "fr,,fl,"}).boards, (Words{"fr", "fl"}));
}

TEST(ControlArguments, a_missing_or_unknown_action_is_refused)
{
  EXPECT_THROW(ControlArguments::parse({}), std::invalid_argument);
  EXPECT_THROW(ControlArguments::parse({"pause"}), std::invalid_argument);
  EXPECT_THROW(ControlArguments::parse({"fr"}), std::invalid_argument);
}

TEST(ControlArguments, an_unknown_option_or_a_service_without_a_name_is_refused)
{
  EXPECT_THROW(ControlArguments::parse({"stop", "--bus", "can0"}), std::invalid_argument);
  EXPECT_THROW(ControlArguments::parse({"stop", "--service"}), std::invalid_argument);
}

TEST(ControlArguments, the_usage_names_every_action)
{
  const std::string usage = ControlArguments::usage();
  EXPECT_EQ(usage.rfind("usage: can_control", 0), 0u);
  EXPECT_NE(usage.find("{start,stop,restart,status}"), std::string::npos);
}

}  // namespace
