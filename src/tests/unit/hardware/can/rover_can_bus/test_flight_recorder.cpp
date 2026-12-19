// FlightRecorder and SnapshotTrigger: the last frames on disk when something goes wrong.
#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"
#include "rover_can_bus/can_supervisor/collectors/recorder/flight_recorder.hpp"
#include "rover_can_bus/can_supervisor/collectors/recorder/snapshot_trigger.hpp"

namespace
{

namespace fs = std::filesystem;
using rover_can_bus::supervisor::FlightRecorder;
using rover_can_bus::supervisor::Level;
using rover_can_bus::supervisor::Row;
using rover_can_bus::supervisor::SnapshotTrigger;
using rover_can_bus::supervisor::Values;

// An empty folder of its own for the running test.
std::string fresh_folder()
{
  const std::string name = testing::UnitTest::GetInstance()->current_test_info()->name();
  const fs::path folder = fs::path(testing::TempDir()) / ("flight_recorder_" + name);
  fs::remove_all(folder);
  return folder.string();
}

FlightRecorder recorder(
  const std::string & folder, std::size_t frames = 3, double window = 10.0,
  std::size_t keep = 2)
{
  return FlightRecorder({"fr", "fl"}, frames, window, folder + "/snapshots", keep);
}

std::string read_text(const fs::path & file)
{
  std::ifstream in(file);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

std::vector<nlohmann::json> lines(const std::string & folder)
{
  std::vector<nlohmann::json> found;
  std::istringstream text(read_text(fs::path(folder) / "frames.jsonl"));
  for (std::string line; std::getline(text, line); ) {
    found.push_back(nlohmann::json::parse(line));
  }
  return found;
}

TEST(FlightRecorder, a_snapshot_holds_the_newest_frames_of_every_board)
{
  const std::string base = fresh_folder();
  FlightRecorder r = recorder(base);
  for (int i = 0; i < 5; ++i) {
    r.take("fr", "rx", static_cast<double>(i), 4, std::vector<uint8_t>(8, static_cast<uint8_t>(i)));
  }
  r.take("fl", "tx", 5.0, 9, std::vector<uint8_t>(5, 0));
  const auto found = lines(r.snapshot("board fr lost", "2026-12-09_10-00-00", 6.0, "report text"));
  ASSERT_EQ(found.size(), 4u);
  const std::vector<std::string> data{
    "0202020202020202", "0303030303030303", "0404040404040404", "0000000000"};
  const std::vector<std::string> boards{"fr", "fr", "fr", "fl"};
  const std::vector<std::string> ways{"rx", "rx", "rx", "tx"};
  const std::vector<int> types{4, 4, 4, 9};
  for (std::size_t i = 0; i < found.size(); ++i) {
    EXPECT_EQ(found[i]["board"], boards[i]);
    EXPECT_EQ(found[i]["dir"], ways[i]);
    EXPECT_EQ(found[i]["type"], types[i]);
    EXPECT_EQ(found[i]["data"], data[i]);
  }
  EXPECT_EQ(found[0]["t"], 2.0);
  EXPECT_EQ(found[1]["t"], 3.0);
  EXPECT_EQ(found[2]["t"], 4.0);
}

TEST(FlightRecorder, frames_older_than_the_window_are_left_out)
{
  FlightRecorder r = recorder(fresh_folder(), 3, 2.0);
  r.take("fr", "rx", 1.0, 4, std::vector<uint8_t>(8, 0));
  r.take("fr", "rx", 9.0, 4, std::vector<uint8_t>(8, 0));
  const auto found = lines(r.snapshot("x", "s1", 10.0, ""));
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0]["t"], 9.0);
}

TEST(FlightRecorder, the_report_is_written_beside_the_frames)
{
  FlightRecorder r = recorder(fresh_folder());
  const fs::path folder = r.snapshot("bus off", "2026-12-09_10-00-00", 1.0, "bus: off\nboards: ok");
  EXPECT_EQ(read_text(folder / "report.txt"), "reason: bus off\nbus: off\nboards: ok\n");
  EXPECT_EQ(folder.filename().string(), "2026-12-09_10-00-00_bus_off");
}

TEST(FlightRecorder, only_the_newest_snapshots_are_kept)
{
  const std::string base = fresh_folder();
  FlightRecorder r = recorder(base, 3, 10.0, 2);
  for (const std::string stamp : {"a1", "a2", "a3"}) {
    r.snapshot("x", stamp, 1.0, "");
  }
  std::vector<std::string> names;
  for (const auto & entry : fs::directory_iterator(base + "/snapshots")) {
    names.push_back(entry.path().filename().string());
  }
  std::sort(names.begin(), names.end());
  EXPECT_EQ(names, (std::vector<std::string>{"a2_x", "a3_x"}));
}

TEST(FlightRecorder, an_unknown_board_is_ignored)
{
  FlightRecorder r = recorder(fresh_folder());
  r.take("nobody", "rx", 0.0, 4, std::vector<uint8_t>(8, 0));
  EXPECT_TRUE(lines(r.snapshot("x", "s", 1.0, "")).empty());
}

Row row(
  const std::string & name, Level level, const std::string & message = "",
  const Values & values = Values())
{
  return Row{"can_supervisor: " + name, level, message, values, ""};
}

using Rows = std::vector<Row>;
using Reason = std::optional<std::string>;

TEST(SnapshotTrigger, a_board_that_gets_lost_triggers_once)
{
  SnapshotTrigger trigger("can_supervisor", 5.0);
  const Rows ok{row("board fr", Level::kOk, "healthy"),
    row("bus can0", Level::kOk, "ok", Values{{"driver", "active"}})};
  const Rows bad{row("board fr", Level::kError, "lost: no frame"),
    row("bus can0", Level::kOk, "ok", Values{{"driver", "active"}})};
  EXPECT_EQ(trigger.check(ok, 0.0), std::nullopt);
  EXPECT_EQ(trigger.check(bad, 1.0), Reason("board fr lost"));
  EXPECT_EQ(trigger.check(bad, 2.0), std::nullopt);
}

TEST(SnapshotTrigger, a_driver_that_is_not_active_triggers)
{
  SnapshotTrigger trigger("can_supervisor", 5.0);
  trigger.check({row("bus can1", Level::kOk, "ok", Values{{"driver", "active"}})}, 0.0);
  const auto found = trigger.check(
    {row("bus can1", Level::kWarn, "driver inactive", Values{{"driver", "inactive"}})}, 1.0);
  EXPECT_EQ(found, Reason("bus can1 driver inactive"));
}

TEST(SnapshotTrigger, bring_up_never_triggers_a_snapshot)
{
  for (const std::string state : {"waiting", "unconfigured", "inactive"}) {
    SnapshotTrigger trigger("can_supervisor", 0.0);
    const Values values{{"driver", state}, {"keeper", "bringing up"}};
    const Rows coming_up{row("bus can0", Level::kWarn, "driver " + state, values),
      row("bus can1", Level::kWarn, "driver " + state, values)};
    EXPECT_EQ(trigger.check(coming_up, 0.0), std::nullopt) << state;
    EXPECT_EQ(trigger.check(coming_up, 1.0), std::nullopt) << state;
  }
}

TEST(SnapshotTrigger, a_driver_that_does_not_come_up_triggers_once_the_keeper_gave_up)
{
  SnapshotTrigger trigger("can_supervisor", 0.0);
  const Rows waiting{row("bus can0", Level::kWarn, "x",
      Values{{"driver", "unconfigured"}, {"keeper", "bringing up"}})};
  EXPECT_EQ(trigger.check(waiting, 0.0), std::nullopt);
  const Rows gave_up{row("bus can0", Level::kWarn, "x",
      Values{{"driver", "unconfigured"}, {"keeper", "gave up after 5 tries"}})};
  EXPECT_EQ(trigger.check(gave_up, 1.0), Reason("bus can0 driver unconfigured"));
}

TEST(SnapshotTrigger, a_board_lost_while_the_drivers_come_up_still_triggers)
{
  SnapshotTrigger trigger("can_supervisor", 0.0);
  const Rows rows{
    row("bus can0", Level::kWarn, "driver waiting",
      Values{{"driver", "waiting"}, {"keeper", "bringing up"}}),
    row("board fr", Level::kError, "lost: no frame")};
  EXPECT_EQ(trigger.check(rows, 0.0), Reason("board fr lost"));
}

TEST(SnapshotTrigger, bus_off_and_under_voltage_trigger)
{
  SnapshotTrigger trigger("can_supervisor", 0.0);
  EXPECT_EQ(
    trigger.check({row("bus can0", Level::kError, "bus off", Values{{"driver", "active"}})}, 0.0),
    Reason("bus can0 bus off"));
  EXPECT_EQ(
    trigger.check({row("system", Level::kError, "under-voltage now")}, 1.0),
    Reason("system under-voltage now"));
}

TEST(SnapshotTrigger, the_holdoff_delays_the_next_snapshot_and_keeps_the_cause)
{
  SnapshotTrigger trigger("can_supervisor", 10.0);
  trigger.check({row("board fr", Level::kOk, "healthy")}, 0.0);
  EXPECT_EQ(
    trigger.check({row("board fr", Level::kError, "lost: x")}, 1.0), Reason("board fr lost"));
  const Rows both{row("board fr", Level::kError, "lost: x"),
    row("board fl", Level::kError, "unhealthy: y")};
  EXPECT_EQ(trigger.check(both, 2.0), std::nullopt);
  EXPECT_EQ(trigger.check(both, 12.0), Reason("board fl unhealthy"));
}

TEST(SnapshotTrigger, the_overall_row_never_triggers)
{
  SnapshotTrigger trigger("can_supervisor", 0.0);
  const Rows rows{row("overall", Level::kError, "can0: board fr lost for 3 s")};
  EXPECT_EQ(trigger.check(rows, 0.0), std::nullopt);
}

TEST(SnapshotTrigger, a_cleared_problem_can_trigger_again)
{
  SnapshotTrigger trigger("can_supervisor", 0.0);
  const Rows bad{row("board fr", Level::kError, "lost: x")};
  EXPECT_EQ(trigger.check(bad, 0.0), Reason("board fr lost"));
  EXPECT_EQ(trigger.check({row("board fr", Level::kOk, "healthy")}, 1.0), std::nullopt);
  EXPECT_EQ(trigger.check(bad, 2.0), Reason("board fr lost"));
}

TEST(FlightRecorder, new_limits_cut_the_ring_at_the_next_frame)
{
  FlightRecorder r = recorder(fresh_folder(), 3);
  for (int i = 0; i < 3; ++i) {
    r.take("fr", "rx", i, 4, std::vector<uint8_t>(1, 0));
  }
  r.set_limits(1, 10.0, 2);
  r.take("fr", "rx", 3.0, 4, std::vector<uint8_t>(1, 1));
  EXPECT_EQ(lines(r.snapshot("x", "s", 4.0, "")).size(), 1u);
}

TEST(SnapshotTrigger, a_new_holdoff_applies_to_the_next_problem)
{
  SnapshotTrigger trigger("can_supervisor", 5.0);
  trigger.check({row("board fr", Level::kOk, "healthy")}, 0.0);
  EXPECT_EQ(
    trigger.check({row("board fr", Level::kError, "lost: no frame")}, 1.0),
    Reason("board fr lost"));
  trigger.set_holdoff(0.0);
  EXPECT_EQ(
    trigger.check({row("board fl", Level::kError, "lost: no frame")}, 1.5),
    Reason("board fl lost"));
}

}  // namespace
