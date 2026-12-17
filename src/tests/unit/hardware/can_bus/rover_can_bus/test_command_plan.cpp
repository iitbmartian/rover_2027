// CommandPlanner and combine: what a control request addresses and the one answer it gets.
#include <gtest/gtest.h>

#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/control/command_plan.hpp"

namespace
{

using rover_can_bus::supervisor::BusAnswer;
using rover_can_bus::supervisor::CommandPlan;
using rover_can_bus::supervisor::CommandPlanner;
using rover_can_bus::supervisor::Forward;
using rover_can_bus::supervisor::combine;

const CommandPlanner kPlanner({{"can0", {"fr", "fl"}}, {"can1", {"wrist", "elbow"}}});

using Names = std::vector<std::string>;

TEST(CommandPlan, nothing_named_addresses_the_whole_stack_of_every_bus)
{
  for (const std::string action : {"start", "stop", "restart"}) {
    const CommandPlan plan = kPlanner.plan(action, {}, "");
    EXPECT_EQ(plan.error, "");
    const std::vector<Forward> expected{{"can0", {}}, {"can1", {}}};
    EXPECT_EQ(plan.forwards, expected) << action;
    EXPECT_EQ(plan.whole, (Names{"can0", "can1"}));
  }
}

TEST(CommandPlan, a_bus_addresses_its_whole_stack)
{
  const CommandPlan plan = kPlanner.plan("stop", {}, "can1");
  EXPECT_EQ(plan.forwards, (std::vector<Forward>{{"can1", {}}}));
  EXPECT_EQ(plan.whole, Names{"can1"});
}

TEST(CommandPlan, boards_go_to_the_manager_of_their_bus)
{
  const CommandPlan plan = kPlanner.plan("stop", {"wrist", "fr"}, "");
  EXPECT_EQ(plan.forwards, (std::vector<Forward>{{"can0", {"fr"}}, {"can1", {"wrist"}}}));
  EXPECT_TRUE(plan.whole.empty());
}

TEST(CommandPlan, boards_on_a_named_bus_must_be_there)
{
  const CommandPlan plan = kPlanner.plan("stop", {"fr"}, "can1");
  EXPECT_EQ(plan.error, "board fr is on can0, not on can1");
  EXPECT_TRUE(plan.forwards.empty());
}

TEST(CommandPlan, boards_on_the_named_bus_go_to_it)
{
  EXPECT_EQ(
    kPlanner.plan("start", {"wrist"}, "can1").forwards,
    (std::vector<Forward>{{"can1", {"wrist"}}}));
}

TEST(CommandPlan, a_request_that_names_nothing_real_is_refused_with_the_reason)
{
  struct Case
  {
    std::string action;
    Names boards;
    std::string bus;
    std::string error;
  };
  const std::vector<Case> cases{
    {"pause", {}, "", "action must be start, stop, restart or status, got pause"},
    {"stop", {"nobody"}, "", "unknown board nobody, boards are fr, fl, wrist, elbow"},
    {"stop", {}, "can9", "unknown bus can9, buses are can0, can1"},
  };
  for (const Case & each : cases) {
    const CommandPlan plan = kPlanner.plan(each.action, each.boards, each.bus);
    EXPECT_EQ(plan.error, each.error);
    EXPECT_TRUE(plan.forwards.empty());
  }
}

TEST(CommandPlan, status_is_planned_like_the_others)
{
  EXPECT_EQ(
    kPlanner.plan("status", {"fr"}, "").forwards, (std::vector<Forward>{{"can0", {"fr"}}}));
}

TEST(CommandPlan, the_answer_is_one_line_per_bus_and_a_success_only_when_all_succeeded)
{
  const auto ok = combine({{"can0", true, "stop all done\n"}, {"can1", true, "stop all done"}});
  EXPECT_TRUE(ok.success);
  EXPECT_EQ(ok.text, "can0: stop all done\ncan1: stop all done");
  const auto failed = combine({{"can0", true, "done"},
        {"can1", false, "the driver did not activate"}});
  EXPECT_FALSE(failed.success);
  EXPECT_NE(failed.text.find("\ncan1: the driver did not activate"), std::string::npos);
}

TEST(CommandPlan, forward_is_plain_data)
{
  EXPECT_EQ((Forward{"can0", {"fr"}}).boards, Names{"fr"});
}

TEST(CommandPlan, an_answer_of_nothing_is_a_failure)
{
  const auto none = combine({});
  EXPECT_FALSE(none.success);
  EXPECT_EQ(none.text, "no bus to ask");
}

}  // namespace
