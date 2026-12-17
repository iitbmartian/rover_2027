// CanSupervisor: trackers, keepers and the planner as one object, driven with a fake clock.
#include <gtest/gtest.h>

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "fakes/supervisor_readings.hpp"
#include "rover_can_bus/can_supervisor/control/supervisor_rules.hpp"

namespace
{

using rover_can_bus::supervisor::BusStep;
using rover_can_bus::supervisor::BusWatch;
using rover_can_bus::supervisor::CanSupervisor;
using rover_can_bus::supervisor::KeeperOptions;
using rover_can_bus::supervisor::Step;
using rover_can_bus::supervisor::SupervisorTimes;

BusWatch watch(const std::string & bus, const std::vector<std::string> & boards)
{
  BusWatch found;
  found.bus = bus;
  found.interface = bus;
  found.driver = "driver_" + bus;
  found.manager = "manager_" + bus;
  found.boards = boards;
  found.health_topic = "can/" + bus + "/health";
  found.get_state_service = "driver_" + bus + "/get_state";
  found.change_state_service = "driver_" + bus + "/change_state";
  found.control_service = "can/" + bus + "/control";
  return found;
}

CanSupervisor supervisor()
{
  return CanSupervisor(
    {watch("can0", {"fr"}), watch("can1", {"wrist"})}, SupervisorTimes{3.0, 2.0, true},
    KeeperOptions{true, 2.0, 3, 10.0}, "can_supervisor", 0.0);
}

// Both drivers answer with these states, both managers report.
void seen(CanSupervisor & s, double now, const std::string & can0, const std::string & can1)
{
  s.take_driver_state("can0", can0, now);
  s.take_driver_state("can1", can1, now);
  s.take_health("can0", fakes::health({fakes::board("fr")}), now);
  s.take_health("can1", fakes::health({fakes::board("wrist")}), now);
}

using Steps = std::vector<BusStep>;

TEST(CanSupervisorLogic, the_buses_come_up_one_after_the_other)
{
  CanSupervisor s = supervisor();
  seen(s, 1.0, "unconfigured", "unconfigured");
  EXPECT_EQ(s.steps(1.0), (Steps{{"can0", Step::kConfigure}}));
  s.step_done("can0", Step::kConfigure, true, 1.1);
  seen(s, 1.2, "inactive", "unconfigured");
  EXPECT_EQ(s.steps(1.2), (Steps{{"can0", Step::kActivate}}));
  s.step_done("can0", Step::kActivate, true, 1.3);
  seen(s, 1.4, "active", "unconfigured");
  EXPECT_EQ(s.steps(1.4), (Steps{{"can1", Step::kConfigure}}));
}

TEST(CanSupervisorLogic, the_second_bus_waits_while_the_first_is_not_confirmed)
{
  CanSupervisor s = supervisor();
  s.take_driver_state("can0", "active", 1.0);
  s.take_driver_state("can1", "unconfigured", 1.0);
  auto deaf = fakes::health();
  deaf.driver_alive = false;
  s.take_health("can0", deaf, 1.0);
  EXPECT_TRUE(s.steps(1.1).empty());
}

TEST(CanSupervisorLogic, a_stop_on_purpose_through_the_supervisor_is_never_recovered)
{
  CanSupervisor s = supervisor();
  seen(s, 1.0, "active", "active");
  const auto plan = s.plan("stop", {}, "can1");
  s.begin(plan);
  s.finish(plan, {{"can1", true}});
  seen(s, 5.0, "active", "inactive");
  EXPECT_TRUE(s.steps(5.0).empty());
  seen(s, 60.0, "active", "unconfigured");
  EXPECT_TRUE(s.steps(60.0).empty());
}

TEST(CanSupervisorLogic, a_command_in_flight_holds_the_keepers_of_its_buses_only)
{
  CanSupervisor s = supervisor();
  seen(s, 1.0, "unconfigured", "active");
  const auto plan = s.plan("restart", {}, "can0");
  s.begin(plan);
  EXPECT_TRUE(s.steps(1.0).empty());
  s.finish(plan, {{"can0", true}});
  seen(s, 2.0, "unconfigured", "active");
  EXPECT_EQ(s.steps(2.0), (Steps{{"can0", Step::kConfigure}}));
}

TEST(CanSupervisorLogic, boards_commands_leave_the_lifecycle_alone)
{
  CanSupervisor s = supervisor();
  seen(s, 1.0, "active", "active");
  const auto plan = s.plan("stop", {"wrist"}, "");
  s.begin(plan);
  s.finish(plan, {{"can1", true}});
  seen(s, 60.0, "active", "unconfigured");
  EXPECT_EQ(s.steps(60.0), (Steps{{"can1", Step::kConfigure}}));
}

TEST(CanSupervisorLogic, a_start_after_a_stop_brings_the_driver_up_again)
{
  CanSupervisor s = supervisor();
  seen(s, 1.0, "active", "active");
  const auto stop = s.plan("stop", {}, "can1");
  s.begin(stop);
  s.finish(stop, {{"can1", true}});
  const auto start = s.plan("start", {}, "can1");
  s.begin(start);
  s.finish(start, {{"can1", false}});  // the manager failed: the supervisor tries itself
  seen(s, 5.0, "active", "inactive");
  EXPECT_EQ(s.steps(5.0), (Steps{{"can1", Step::kActivate}}));
}

TEST(CanSupervisorLogic, the_rows_show_the_note_of_the_keeper)
{
  CanSupervisor s = supervisor();
  seen(s, 1.0, "active", "inactive");
  const auto plan = s.plan("stop", {}, "can1");
  s.begin(plan);
  s.finish(plan, {{"can1", true}});
  seen(s, 2.0, "active", "inactive");
  const auto rows = s.rows(2.0, {}, {}, std::nullopt, "");
  EXPECT_EQ(rows.back().message, "can1: driver inactive (stopped by command)");
}

TEST(CanSupervisorLogic, an_invalid_plan_changes_nothing)
{
  CanSupervisor s = supervisor();
  const auto plan = s.plan("stop", {"nobody"}, "");
  EXPECT_FALSE(plan.error.empty());
  s.begin(plan);
  seen(s, 60.0, "active", "unconfigured");
  EXPECT_EQ(s.steps(60.0), (Steps{{"can1", Step::kConfigure}}));  // still wanted up
}

TEST(CanSupervisorLogic, new_timeouts_and_keeper_options_apply_to_every_bus)
{
  CanSupervisor s = supervisor();
  seen(s, 1.0, "active", "active");
  s.set_keeper_options(KeeperOptions{false, 2.0, 3, 10.0});
  s.set_times(SupervisorTimes{3.0, 0.5, true});
  EXPECT_TRUE(s.steps(1.4).empty());
  const auto rows = s.rows(1.8, {}, {}, std::nullopt, "");  // 0.8 s since the answers
  EXPECT_EQ(rows.front().level, rover_can_bus::supervisor::Level::kError);
  EXPECT_NE(rows.front().message.find("driver not answering"), std::string::npos);
}

}  // namespace
