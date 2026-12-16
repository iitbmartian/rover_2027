// DriverKeeper: the next lifecycle step of one driver. It brings a driver up, brings a fallen one
// back after a pause, and never undoes a stop that somebody chose.
#include <gtest/gtest.h>

#include <optional>
#include <string>

#include "rover_can_bus/can_supervisor/control/driver_keeper.hpp"

namespace
{

using rover_can_bus::supervisor::DriverKeeper;
using rover_can_bus::supervisor::KeeperOptions;
using rover_can_bus::supervisor::Phase;
using rover_can_bus::supervisor::Step;

using Decision = std::optional<Step>;

DriverKeeper keeper(bool recover = true, double recover_after = 2.0, int max_retries = 3)
{
  return DriverKeeper(KeeperOptions{recover, recover_after, max_retries, 10.0});
}

Decision decide(
  DriverKeeper & k, double now, const std::string & state, bool confirmed = true,
  bool may_start = true, std::optional<double> state_time = std::nullopt)
{
  return k.decide(now, state, state_time.value_or(now), confirmed, may_start);
}

// Starts through configure and activate; returns the time after.
double bring_up(DriverKeeper & k, double now = 0.0)
{
  EXPECT_EQ(decide(k, now, "unconfigured"), Decision(Step::kConfigure));
  k.done(Step::kConfigure, true, now);
  EXPECT_EQ(decide(k, now + 0.5, "inactive"), Decision(Step::kActivate));
  k.done(Step::kActivate, true, now + 0.5);
  EXPECT_EQ(decide(k, now + 1.0, "active"), std::nullopt);
  return now + 1.0;
}

TEST(DriverKeeper, it_configures_then_activates_at_once)
{
  DriverKeeper k = keeper();
  bring_up(k);
  EXPECT_EQ(k.phase(), Phase::kUp);
}

TEST(DriverKeeper, an_unconfigured_driver_waits_for_the_earlier_buses)
{
  DriverKeeper k = keeper();
  EXPECT_EQ(decide(k, 0.0, "unconfigured", true, false), std::nullopt);
  EXPECT_EQ(decide(k, 1.0, "unconfigured", true, true), Decision(Step::kConfigure));
}

TEST(DriverKeeper, the_bus_is_settled_when_the_manager_sees_the_driver)
{
  DriverKeeper k = keeper();
  EXPECT_EQ(decide(k, 0.0, "active", false), std::nullopt);
  EXPECT_EQ(k.phase(), Phase::kStarting);
  EXPECT_EQ(decide(k, 1.0, "active", true), std::nullopt);
  EXPECT_EQ(k.phase(), Phase::kUp);
}

TEST(DriverKeeper, a_manager_that_never_confirms_does_not_hold_the_next_bus_for_ever)
{
  DriverKeeper k = keeper();
  decide(k, 0.0, "active", false);
  decide(k, 9.0, "active", false);
  EXPECT_EQ(k.phase(), Phase::kStarting);
  decide(k, 10.5, "active", false);
  EXPECT_EQ(k.phase(), Phase::kUp);
}

TEST(DriverKeeper, no_second_step_while_one_is_running)
{
  DriverKeeper k = keeper();
  EXPECT_EQ(decide(k, 0.0, "unconfigured"), Decision(Step::kConfigure));
  EXPECT_EQ(decide(k, 0.1, "unconfigured"), std::nullopt);
}

TEST(DriverKeeper, a_reading_older_than_the_last_step_is_not_trusted)
{
  DriverKeeper k = keeper();
  decide(k, 0.0, "unconfigured");
  k.done(Step::kConfigure, true, 1.0);
  EXPECT_EQ(decide(k, 1.1, "unconfigured", true, true, 0.9), std::nullopt);
  EXPECT_EQ(decide(k, 1.2, "inactive", true, true, 1.1), Decision(Step::kActivate));
}

TEST(DriverKeeper, a_driver_that_fell_to_unconfigured_comes_back_after_the_pause)
{
  DriverKeeper k = keeper();
  const double t = bring_up(k);
  EXPECT_EQ(decide(k, t + 1.0, "unconfigured"), std::nullopt);
  EXPECT_EQ(decide(k, t + 2.9, "unconfigured"), std::nullopt);
  EXPECT_EQ(decide(k, t + 3.1, "unconfigured"), Decision(Step::kConfigure));
}

TEST(DriverKeeper, after_a_configure_it_goes_on_with_the_activate_at_once)
{
  DriverKeeper k = keeper();
  const double t = bring_up(k);
  decide(k, t + 1.0, "unconfigured");
  EXPECT_EQ(decide(k, t + 3.1, "unconfigured"), Decision(Step::kConfigure));
  k.done(Step::kConfigure, true, t + 3.2);
  EXPECT_EQ(decide(k, t + 3.3, "inactive"), Decision(Step::kActivate));
}

TEST(DriverKeeper, a_driver_that_somebody_deactivated_stays_down)
{
  DriverKeeper k = keeper();
  const double t = bring_up(k);
  EXPECT_EQ(decide(k, t + 1.0, "inactive"), std::nullopt);
  EXPECT_EQ(decide(k, t + 60.0, "inactive"), std::nullopt);
}

TEST(DriverKeeper, recovery_off_leaves_a_fallen_driver_alone)
{
  DriverKeeper k = keeper(false);
  const double t = bring_up(k);
  EXPECT_EQ(decide(k, t + 60.0, "unconfigured"), std::nullopt);
}

TEST(DriverKeeper, a_stop_on_purpose_is_never_undone)
{
  DriverKeeper k = keeper();
  const double t = bring_up(k);
  k.stop_on_purpose();
  EXPECT_EQ(k.phase(), Phase::kStopped);
  EXPECT_EQ(k.note(), "stopped by command");
  EXPECT_EQ(decide(k, t + 60.0, "unconfigured"), std::nullopt);
  EXPECT_EQ(decide(k, t + 61.0, "inactive"), std::nullopt);
}

TEST(DriverKeeper, a_start_command_wakes_a_stopped_driver_up_again)
{
  DriverKeeper k = keeper();
  const double t = bring_up(k);
  k.stop_on_purpose();
  k.start_wanted();
  EXPECT_EQ(k.phase(), Phase::kStarting);
  EXPECT_EQ(decide(k, t + 1.0, "inactive"), Decision(Step::kActivate));
}

TEST(DriverKeeper, a_command_in_flight_holds_the_keeper)
{
  DriverKeeper k = keeper();
  k.hold(true);
  EXPECT_EQ(decide(k, 0.0, "unconfigured"), std::nullopt);
  k.hold(false);
  EXPECT_EQ(decide(k, 0.1, "unconfigured"), Decision(Step::kConfigure));
}

TEST(DriverKeeper, a_failed_step_is_tried_again_after_the_pause_and_given_up_after_the_limit)
{
  DriverKeeper k = keeper();
  double now = 0.0;
  for (int tries = 1; tries <= 3; ++tries) {
    EXPECT_EQ(decide(k, now, "unconfigured"), Decision(Step::kConfigure));
    k.done(Step::kConfigure, false, now);
    EXPECT_EQ(decide(k, now + 1.0, "unconfigured"), std::nullopt);  // inside the pause
    now += 2.5;
    if (tries < 3) {
      EXPECT_EQ(k.phase(), Phase::kStarting);
    }
  }
  EXPECT_EQ(k.phase(), Phase::kGaveUp);
  EXPECT_EQ(k.note(), "gave up after 3 tries");
  EXPECT_EQ(decide(k, now + 100.0, "unconfigured"), std::nullopt);
}

TEST(DriverKeeper, a_driver_that_got_active_resets_the_tries)
{
  DriverKeeper k = keeper();
  decide(k, 0.0, "unconfigured");
  k.done(Step::kConfigure, false, 0.0);
  EXPECT_EQ(decide(k, 2.5, "unconfigured"), Decision(Step::kConfigure));
  k.done(Step::kConfigure, true, 2.5);
  decide(k, 3.0, "inactive");
  k.done(Step::kActivate, true, 3.0);
  decide(k, 4.0, "active");
  EXPECT_EQ(k.note(), "");
}

TEST(DriverKeeper, a_driver_with_no_answer_or_finalized_gets_no_step)
{
  DriverKeeper k = keeper();
  EXPECT_EQ(decide(k, 0.0, "no answer"), std::nullopt);
  EXPECT_EQ(decide(k, 0.0, "finalized"), std::nullopt);
  EXPECT_EQ(decide(k, 0.0, "waiting"), std::nullopt);
}

TEST(DriverKeeper, the_note_says_what_it_is_doing)
{
  DriverKeeper k = keeper();
  EXPECT_EQ(k.note(), "bringing up");
  const double t = bring_up(k);
  EXPECT_EQ(k.note(), "");
  decide(k, t + 3.0, "unconfigured");
  decide(k, t + 6.0, "unconfigured");
  k.done(Step::kConfigure, false, t + 6.0);
  EXPECT_EQ(k.note(), "recovering, try 2 of 3");
}

TEST(DriverKeeper, a_driver_found_inactive_at_the_start_is_left_alone)
{
  // A supervisor that restarts meets a driver somebody stopped: it stays stopped.
  DriverKeeper k = keeper();
  EXPECT_EQ(decide(k, 0.0, "inactive"), std::nullopt);
  EXPECT_EQ(k.phase(), Phase::kStopped);
  EXPECT_EQ(k.note(), "left inactive");
  EXPECT_EQ(decide(k, 60.0, "inactive"), std::nullopt);
  EXPECT_EQ(k.phase(), Phase::kStopped);  // the buses after it are not held up
}

TEST(DriverKeeper, a_stopped_driver_that_was_left_alone_starts_on_command)
{
  DriverKeeper k = keeper();
  decide(k, 0.0, "inactive");
  k.start_wanted();
  EXPECT_EQ(decide(k, 1.0, "inactive"), Decision(Step::kActivate));
}

TEST(DriverKeeper, new_options_are_used_from_the_next_decision)
{
  DriverKeeper k = keeper();
  const double t = bring_up(k);
  k.set_options(KeeperOptions{false, 2.0, 3, 10.0});
  EXPECT_EQ(decide(k, t + 60.0, "unconfigured"), std::nullopt);
}

}  // namespace
