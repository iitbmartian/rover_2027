// BusTracker: what a bus shows at a time, with a fake clock.
#include <gtest/gtest.h>

#include <limits>
#include <string>

#include "fakes/supervisor_readings.hpp"
#include "rover_can_bus/can_supervisor/status/bus_tracker.hpp"

namespace
{

using rover_can_bus::supervisor::BusTracker;
using rover_can_bus::supervisor::BusWatch;

BusWatch watch()
{
  BusWatch found;
  found.bus = "can0";
  found.interface = "can0";
  found.driver = "can_bus_can0";
  found.manager = "can_manager_can0";
  found.boards = {"fr", "fl"};
  found.health_topic = "can/can0/health";
  found.get_state_service = "can_bus_can0/get_state";
  found.change_state_service = "can_bus_can0/change_state";
  found.control_service = "can/can0/control";
  return found;
}

BusTracker tracker(bool manager_expected = true)
{
  return BusTracker(watch(), 3.0, 2.0, 100.0, manager_expected);
}

TEST(BusTracker, before_anything_arrives_the_bus_is_waiting)
{
  const auto reading = tracker().reading(100.5);
  EXPECT_EQ(reading.driver_state, "waiting");
  EXPECT_EQ(reading.manager, "waiting");
  EXPECT_FALSE(reading.health.has_value());
}

TEST(BusTracker, nothing_arriving_for_long_is_no_answer_and_silent)
{
  const auto reading = tracker().reading(103.1);
  EXPECT_EQ(reading.driver_state, "no answer");
  EXPECT_EQ(reading.manager, "silent");
}

TEST(BusTracker, a_driver_state_holds_until_the_timeout)
{
  BusTracker track = tracker();
  track.take_driver_state("active", 101.0);
  EXPECT_EQ(track.reading(102.9).driver_state, "active");
  EXPECT_EQ(track.reading(103.1).driver_state, "no answer");
}

TEST(BusTracker, the_manager_is_alive_while_its_health_arrives)
{
  BusTracker track = tracker();
  track.take_health(fakes::health({fakes::board("fr")}), 101.0);
  EXPECT_EQ(track.reading(103.9).manager, "alive");
  EXPECT_TRUE(track.reading(103.9).health.has_value());
  const auto silent = track.reading(104.1);
  EXPECT_EQ(silent.manager, "silent");
  EXPECT_FALSE(silent.health.has_value());
}

TEST(BusTracker, a_new_report_brings_the_manager_back)
{
  BusTracker track = tracker();
  track.take_health(fakes::health(), 101.0);
  EXPECT_EQ(track.reading(110.0).manager, "silent");
  track.take_health(fakes::health(), 110.0);
  EXPECT_EQ(track.reading(110.5).manager, "alive");
}

TEST(BusTracker, a_manager_that_is_not_expected_is_off)
{
  const auto reading = tracker(false).reading(120.0);
  EXPECT_EQ(reading.manager, "off");
  EXPECT_FALSE(reading.health.has_value());
}

TEST(BusTracker, the_driver_is_confirmed_when_the_manager_sees_its_diagnostics)
{
  BusTracker track = tracker();
  EXPECT_FALSE(track.confirmed(101.0));
  auto deaf = fakes::health();
  deaf.driver_alive = false;
  track.take_health(deaf, 101.0);
  EXPECT_FALSE(track.confirmed(101.5));
  track.take_health(fakes::health(), 102.0);
  EXPECT_TRUE(track.confirmed(102.5));
}

TEST(BusTracker, without_a_manager_the_driver_is_confirmed_by_itself)
{
  EXPECT_TRUE(tracker(false).confirmed(100.0));
}

TEST(BusTracker, the_state_time_tells_when_the_driver_last_answered)
{
  BusTracker track = tracker();
  EXPECT_EQ(track.state_time(), -std::numeric_limits<double>::infinity());
  track.take_driver_state("inactive", 101.5);
  EXPECT_EQ(track.state_time(), 101.5);
}

TEST(BusTracker, the_reading_carries_the_expected_boards_and_the_note)
{
  const auto reading = tracker().reading(100.1, "bringing up");
  EXPECT_EQ(reading.boards, (std::vector<std::string>{"fr", "fl"}));
  EXPECT_EQ(reading.bus, "can0");
  EXPECT_EQ(reading.interface, "can0");
  EXPECT_EQ(reading.note, "bringing up");
}

TEST(BusTracker, new_timeouts_judge_the_state_already_held)
{
  BusTracker t = tracker();
  t.take_driver_state("active", 101.0);
  EXPECT_EQ(t.reading(102.5).driver_state, "active");  // 1.5 s old, the timeout is 2 s
  t.set_timeouts(3.0, 1.0);
  EXPECT_EQ(t.reading(102.5).driver_state, "no answer");
}

}  // namespace
