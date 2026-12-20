// CanSummary: one row per bus and board, a system row, and one overall row with its reason.
#include <gtest/gtest.h>

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "fakes/supervisor_readings.hpp"
#include "rover_can_bus/can_supervisor/status/can_summary.hpp"

namespace
{

using fakes::board;
using fakes::bus;
using fakes::health;
using rover_can_bus::supervisor::BoardReading;
using rover_can_bus::supervisor::BusReading;
using rover_can_bus::supervisor::CanSummary;
using rover_can_bus::supervisor::HealthReading;
using rover_can_bus::supervisor::Level;
using rover_can_bus::supervisor::Report;
using rover_can_bus::supervisor::Row;
using rover_can_bus::supervisor::SystemReading;
using rover_can_bus::supervisor::Values;

const CanSummary kSummary("can_supervisor");
const char kPrefix[] = "can_supervisor: ";

using Found = std::map<std::string, Row>;

Found rows(
  const std::vector<BusReading> & buses, const std::optional<SystemReading> & system = std::nullopt,
  const std::string & snapshot = "")
{
  Found found;
  for (const Row & row : kSummary.rows(buses, system, snapshot)) {
    found[row.name.substr(std::string(kPrefix).size())] = row;
  }
  return found;
}

BusReading with_health(BusReading reading, const HealthReading & given)
{
  reading.health = given;
  return reading;
}

TEST(CanSummary, all_ok_counts_buses_and_boards)
{
  const Found found = rows({bus("can0", {"fr", "fl"}), bus("can1", {"wrist"})});
  EXPECT_EQ(found.at("overall").level, Level::kOk);
  EXPECT_EQ(found.at("overall").message, "2 buses and 3 boards ok");
  EXPECT_EQ(found.at("bus can0").message, "ok");
  EXPECT_EQ(found.at("board fr").message, "healthy");
}

TEST(CanSummary, the_overall_row_comes_last_and_the_system_row_before_it)
{
  std::vector<std::string> names;
  for (const Row & row : kSummary.rows({bus("can0", {"fr"})}, SystemReading(), "")) {
    names.push_back(row.name);
  }
  const std::vector<std::string> expected{
    "can_supervisor: bus can0", "can_supervisor: board fr", "can_supervisor: system",
    "can_supervisor: overall"};
  EXPECT_EQ(names, expected);
}

struct DriverCase
{
  std::string state;
  Level level;
  std::string phrase;
};

TEST(CanSummary, a_driver_that_is_not_active)
{
  const std::vector<DriverCase> cases{
    {"inactive", Level::kWarn, "driver inactive"},
    {"unconfigured", Level::kWarn, "driver unconfigured"},
    {"no answer", Level::kError, "driver not answering"},
    {"finalized", Level::kError, "driver finalized"},
    {"waiting", Level::kWarn, "driver state not read yet"},
  };
  for (const DriverCase & each : cases) {
    BusReading reading = bus("can1", {"wrist"});
    reading.driver_state = each.state;
    const Found found = rows({reading});
    EXPECT_EQ(found.at("bus can1").level, each.level) << each.state;
    EXPECT_EQ(found.at("overall").message, "can1: " + each.phrase) << each.state;
  }
}

TEST(CanSummary, the_keeper_note_stands_beside_the_driver_state)
{
  BusReading reading = bus("can1");
  reading.driver_state = "inactive";
  reading.note = "stopped by command";
  EXPECT_EQ(rows({reading}).at("overall").message, "can1: driver inactive (stopped by command)");
}

TEST(CanSummary, a_silent_manager_is_an_error_and_its_boards_are_unknown)
{
  BusReading reading = bus("can0", {"fr"});
  reading.manager = "silent";
  reading.health.reset();
  const Found found = rows({reading});
  EXPECT_EQ(found.at("bus can0").level, Level::kError);
  EXPECT_EQ(found.at("overall").message, "can0: manager silent");
  EXPECT_EQ(found.at("board fr").level, Level::kWarn);
  EXPECT_EQ(found.at("board fr").message, "unknown: manager silent");
}

TEST(CanSummary, a_manager_not_launched_is_not_a_problem)
{
  BusReading reading = bus("can0", {"fr"});
  reading.manager = "off";
  reading.health.reset();
  const Found found = rows({reading});
  // the boards are unknown, nothing judges them
  EXPECT_EQ(found.at("overall").level, Level::kWarn);
  EXPECT_EQ(found.at("overall").message, "can0: boards unknown, no manager");
}

TEST(CanSummary, a_lost_board_is_named_with_its_time)
{
  BoardReading lost = board("wrist", "lost");
  lost.in_state = 3.2;
  lost.reason = "no frame for 1 s";
  BusReading reading = with_health(bus("can1", {"wrist"}), health({lost}));
  reading.driver_state = "inactive";
  const Found found = rows({reading});
  EXPECT_EQ(found.at("overall").level, Level::kError);
  EXPECT_EQ(found.at("overall").message, "can1: driver inactive; board wrist lost for 3 s");
  EXPECT_EQ(found.at("board wrist").message, "lost: no frame for 1 s");
}

TEST(CanSummary, board_levels)
{
  const std::vector<std::pair<std::string, Level>> cases{
    {"healthy", Level::kOk}, {"stopped", Level::kOk}, {"unknown", Level::kWarn},
    {"unhealthy", Level::kError}, {"lost", Level::kError}};
  for (const auto & [state, level] : cases) {
    const Found found = rows({with_health(bus("can0", {"fr"}), health({board("fr", state)}))});
    EXPECT_EQ(found.at("board fr").level, level) << state;
  }
}

TEST(CanSummary, a_stopped_board_is_not_a_problem)
{
  const Found found = rows({with_health(bus("can0", {"fr"}), health({board("fr", "stopped")}))});
  EXPECT_EQ(found.at("overall").message, "1 bus and 1 board ok");
}

TEST(CanSummary, a_board_missing_from_the_report_is_unknown)
{
  const Found found = rows({with_health(bus("can0", {"fr", "fl"}), health({board("fr")}))});
  EXPECT_EQ(found.at("board fl").message, "unknown: not in the manager's report");
  EXPECT_EQ(found.at("overall").message, "can0: board fl unknown");
}

TEST(CanSummary, bus_states_of_the_manager)
{
  struct Case
  {
    HealthReading reading;
    Level level;
    std::string phrase;
  };
  HealthReading down = health();
  down.connected = false;
  down.bus_state = "not connected";
  HealthReading off = health();
  off.bus_state = "bus off";
  HealthReading passive = health();
  passive.bus_state = "error passive";
  HealthReading deaf = health();
  deaf.driver_alive = false;
  const std::vector<Case> cases{
    {down, Level::kError, "not connected"},
    {off, Level::kError, "bus off"},
    {passive, Level::kWarn, "bus error passive"},
    {deaf, Level::kError, "driver sends no diagnostics"},
  };
  for (const Case & each : cases) {
    const Found found = rows({with_health(bus("can0"), each.reading)});
    EXPECT_EQ(found.at("bus can0").level, each.level) << each.phrase;
    EXPECT_EQ(found.at("overall").message, "can0: " + each.phrase);
  }
}

TEST(CanSummary, a_driver_that_is_not_active_does_not_also_report_missing_diagnostics)
{
  HealthReading deaf = health();
  deaf.driver_alive = false;
  BusReading reading = with_health(bus("can0"), deaf);
  reading.driver_state = "inactive";
  EXPECT_EQ(rows({reading}).at("overall").message, "can0: driver inactive");
}

TEST(CanSummary, collector_reports_raise_the_level_and_add_their_values)
{
  const Report report{
    Level::kWarn, "bitrate 250000, configs say 500000: run setup_can.sh",
    Values{{"iface_bitrate", "250000"}}};
  BusReading reading = bus("can0", {"fr"});
  reading.reports = {report};
  const Found found = rows({reading});
  EXPECT_EQ(found.at("bus can0").level, Level::kWarn);
  EXPECT_EQ(found.at("bus can0").values.text("iface_bitrate"), "250000");
  EXPECT_EQ(found.at("overall").message,
      "can0: bitrate 250000, configs say 500000: run setup_can.sh");
}

TEST(CanSummary, board_details_add_values_and_warnings)
{
  BoardReading slow = board("fl");
  slow.extra_level = Level::kWarn;
  slow.extra_text = "rate 20 of 50 Hz";
  slow.extra_values = Values{{"sensors_rate", "20"}};
  const Found found = rows({with_health(bus("can0", {"fl"}), health({slow}))});
  EXPECT_EQ(found.at("board fl").level, Level::kWarn);
  EXPECT_EQ(found.at("board fl").values.text("sensors_rate"), "20");
  EXPECT_EQ(found.at("overall").message, "can0: board fl rate 20 of 50 Hz");
}

TEST(CanSummary, a_board_that_restarted_with_an_under_voltage_is_a_named_finding)
{
  BoardReading restarted = board("fr");
  restarted.restarts_recent = 2;
  SystemReading system;
  system.under_voltage = true;
  system.reports = {Report{Level::kError, "under-voltage now", {}}};
  const Found found = rows({with_health(bus("can0", {"fr"}), health({restarted}))}, system);
  EXPECT_NE(
    found.at("overall").message.find(
      "board fr restarted 2 times with under-voltage flagged: check the supply"),
    std::string::npos);
}

TEST(CanSummary, a_restart_without_an_under_voltage_is_no_finding)
{
  BoardReading restarted = board("fr");
  restarted.restarts_recent = 1;
  const Found found =
    rows({with_health(bus("can0", {"fr"}), health({restarted}))}, SystemReading());
  EXPECT_EQ(found.at("overall").message, "1 bus and 1 board ok");
}

TEST(CanSummary, the_system_row_shows_its_reports)
{
  SystemReading system;
  system.reports = {Report{Level::kWarn, "soc 82 C", Values{{"soc_temperature", "82"}}}};
  const Found found = rows({bus("can0")}, system);
  EXPECT_EQ(found.at("system").level, Level::kWarn);
  EXPECT_EQ(found.at("system").values.text("soc_temperature"), "82");
  EXPECT_EQ(found.at("overall").message, "system: soc 82 C");
}

TEST(CanSummary, the_snapshot_path_is_named_while_something_is_wrong)
{
  BoardReading lost = board("fr", "lost");
  lost.in_state = 2.0;
  const Found found =
    rows({with_health(bus("can0", {"fr"}), health({lost}))}, std::nullopt, "/tmp/snap1");
  const std::string tail = "; snapshot /tmp/snap1";
  const std::string & message = found.at("overall").message;
  ASSERT_GE(message.size(), tail.size());
  EXPECT_EQ(message.substr(message.size() - tail.size()), tail);
  EXPECT_EQ(found.at("overall").values.text("snapshot"), "/tmp/snap1");
  const Found ok = rows({bus("can0", {"fr"})}, std::nullopt, "/tmp/snap1");
  EXPECT_EQ(ok.at("overall").message.find("snapshot"), std::string::npos);
}

}  // namespace
