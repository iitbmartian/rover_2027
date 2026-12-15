// CanDoctor: the checklist of `rover can doctor`, from the rows of can/status.
#include <gtest/gtest.h>

#include <algorithm>
#include <optional>
#include <string>
#include <vector>

#include "fakes/fake_machine.hpp"
#include "fakes/supervisor_readings.hpp"
#include "rover_can_bus/can_doctor/can_doctor.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine/interface_collector.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine/power_collector.hpp"
#include "rover_can_bus/can_supervisor/status/can_summary.hpp"

namespace
{

using fakes::board;
using fakes::bus;
using fakes::health;
using rover_can_bus::doctor::CanDoctor;
using rover_can_bus::doctor::Verdict;
using rover_can_bus::doctor::VerdictLevel;
using rover_can_bus::supervisor::BusReading;
using rover_can_bus::supervisor::CanSummary;
using rover_can_bus::supervisor::HealthReading;
using rover_can_bus::supervisor::InterfaceCollector;
using rover_can_bus::supervisor::InterfaceExpectation;
using rover_can_bus::supervisor::Level;
using rover_can_bus::supervisor::PowerCollector;
using rover_can_bus::supervisor::Report;
using rover_can_bus::supervisor::SystemReading;
using rover_can_bus::supervisor::Values;

const CanDoctor kDoctor("can_supervisor");
const char kSetup[] = "sudo setup_can.sh";

std::vector<Verdict> verdicts(
  const std::vector<BusReading> & buses, const std::optional<SystemReading> & system = std::nullopt,
  bool direct = false)
{
  return kDoctor.verdicts(CanSummary("can_supervisor").rows(buses, system, ""), direct);
}

std::vector<Verdict> find(const std::vector<Verdict> & found, const std::string & start)
{
  std::vector<Verdict> matching;
  for (const Verdict & verdict : found) {
    if (verdict.text.rfind(start, 0) == 0) {
      matching.push_back(verdict);
    }
  }
  return matching;
}

bool has(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

BusReading with_health(BusReading reading, const HealthReading & given)
{
  reading.health = given;
  return reading;
}

TEST(CanDoctor, a_healthy_system_passes_every_check)
{
  const auto found =
    verdicts({bus("can0", {"fr", "fl"}), bus("can1", {"wrist"})}, SystemReading());
  std::vector<std::string> texts;
  for (const Verdict & verdict : found) {
    EXPECT_EQ(verdict.level, VerdictLevel::kPass) << verdict.text;
    texts.push_back(verdict.text);
  }
  EXPECT_EQ(CanDoctor::exit_code(found), 0);
  const auto listed = [&texts](const std::string & text) {
      return std::find(texts.begin(), texts.end(), text) != texts.end();
    };
  EXPECT_TRUE(listed("can0: driver active"));
  EXPECT_TRUE(listed("can0: manager alive"));
  EXPECT_TRUE(listed("board fr: healthy, 50.0 Hz"));
}

TEST(CanDoctor, a_lost_board_fails_with_a_hint)
{
  auto lost = board("wrist", "lost");
  lost.in_state = 3.0;
  lost.reason = "no frame for 1 s";
  const auto found = verdicts({with_health(bus("can1", {"wrist"}), health({lost}))});
  const auto matching = find(found, "board wrist");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kFail);
  EXPECT_EQ(matching[0].text, "board wrist: lost: no frame for 1 s");
  EXPECT_TRUE(has(matching[0].fix, "candump"));
  EXPECT_EQ(CanDoctor::exit_code(found), 1);
}

TEST(CanDoctor, an_unhealthy_board_fails_and_an_unknown_one_warns)
{
  auto unhealthy = board("fr", "unhealthy");
  unhealthy.reason = "no heartbeat";
  const auto boards = health({unhealthy, board("fl", "unknown")});
  const auto found = verdicts({with_health(bus("can0", {"fr", "fl"}), boards)});
  EXPECT_EQ(find(found, "board fr")[0].level, VerdictLevel::kFail);
  EXPECT_EQ(find(found, "board fl")[0].level, VerdictLevel::kWarn);
}

TEST(CanDoctor, an_unhealthy_board_is_sent_to_the_board_nodes_when_nobody_beats_it)
{
  auto quiet = board("fr", "unhealthy");
  quiet.reason = "no heartbeat for more than 0.5 s, none is being sent to it";
  auto found = verdicts({with_health(bus("can0", {"fr"}), health({quiet}))});
  const auto matching = find(found, "board fr");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kFail);
  EXPECT_TRUE(has(matching[0].fix, "actuators.launch.py"));
  auto wrong = board("fr", "unhealthy");
  wrong.reason = "wrong heartbeat reply for more than 0.5 s";
  found = verdicts({with_health(bus("can0", {"fr"}), health({wrong}))});
  EXPECT_TRUE(has(find(found, "board fr")[0].fix, "firmware"));
}

TEST(CanDoctor, a_slow_board_warns_with_its_rate)
{
  auto slow = board("fl");
  slow.extra_level = Level::kWarn;
  slow.extra_text = "sensors 20 of 50 Hz";
  const auto found = verdicts({with_health(bus("can0", {"fl"}), health({slow}))});
  const auto matching = find(found, "board fl");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kWarn);
  EXPECT_TRUE(has(matching[0].text, "sensors 20 of 50 Hz"));
}

TEST(CanDoctor, a_driver_that_is_not_active)
{
  struct Case
  {
    std::string state;
    VerdictLevel level;
    std::string fix;
  };
  const std::vector<Case> cases{
    {"inactive", VerdictLevel::kWarn, "rover can start --bus can1"},
    {"unconfigured", VerdictLevel::kWarn, "rover can start --bus can1"},
    {"no answer", VerdictLevel::kFail, "ros2 lifecycle get /can_bus_can1"},
    {"finalized", VerdictLevel::kFail, "ros2 launch rover_can_bus can.launch.py"},
  };
  for (const Case & each : cases) {
    BusReading reading = bus("can1", {"wrist"});
    reading.driver_state = each.state;
    reading.driver_node = "can_bus_can1";
    const auto matching = find(verdicts({reading}), "can1: driver");
    ASSERT_EQ(matching.size(), 1u) << each.state;
    EXPECT_EQ(matching[0].level, each.level) << each.state;
    EXPECT_TRUE(has(matching[0].fix, each.fix)) << each.state << ": " << matching[0].fix;
  }
}

TEST(CanDoctor, a_silent_manager_fails)
{
  BusReading reading = bus("can0", {"fr"});
  reading.manager = "silent";
  reading.manager_node = "can_manager_can0";
  reading.health.reset();
  const auto matching = find(verdicts({reading}), "can0: manager");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kFail);
  EXPECT_EQ(matching[0].text, "can0: manager silent");
  EXPECT_TRUE(has(matching[0].fix, "can_manager_can0"));
}

TEST(CanDoctor, bus_off_and_a_disconnected_bus_fail)
{
  auto off = health();
  off.bus_state = "bus off";
  EXPECT_EQ(
    find(verdicts({with_health(bus("can0"), off)}), "can0: bus")[0].level, VerdictLevel::kFail);
  auto down = health();
  down.connected = false;
  down.bus_state = "not connected";
  EXPECT_EQ(
    find(verdicts({with_health(bus("can0"), down)}), "can0: bus")[0].level, VerdictLevel::kFail);
}

TEST(CanDoctor, unknown_ids_on_the_bus_warn)
{
  auto given = health();
  given.unknown_ids = 12;
  const auto matching = find(verdicts({with_health(bus("can0"), given)}), "can0: unknown ids");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kWarn);
  EXPECT_TRUE(has(matching[0].text, "12"));
  EXPECT_TRUE(has(matching[0].fix, "configs/can/boards.yaml"));
}

TEST(CanDoctor, the_interface_check_names_a_wrong_bitrate_and_the_fix)
{
  fakes::FakeRunner runner;
  fakes::IpOptions wrong;
  wrong.bitrate = 250000;
  runner.answer("ip -json -details -statistics link show can0", 0, fakes::ip_output(wrong));
  const Report report =
    InterfaceCollector(InterfaceExpectation{"can0", 500000, 4, 100}, runner, kSetup, 3.0).collect();
  BusReading reading = bus("can0");
  reading.reports = {report};
  const auto matching = find(verdicts({reading}), "can0: interface");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kWarn);
  EXPECT_TRUE(has(matching[0].text, "bitrate is 250000, configs say 500000"));
  EXPECT_TRUE(has(matching[0].fix, kSetup) || has(matching[0].text, kSetup));
}

TEST(CanDoctor, an_error_passive_interface_names_its_bus_in_the_fix)
{
  fakes::FakeRunner runner;
  fakes::IpOptions passive;
  passive.state = "ERROR-PASSIVE";
  runner.answer("ip -json -details -statistics link show can1", 0, fakes::ip_output(passive));
  const Report report =
    InterfaceCollector(InterfaceExpectation{"can1", 500000, 4, 100}, runner, kSetup, 3.0).collect();
  BusReading reading = bus("can1");
  reading.reports = {report};
  const auto matching = find(verdicts({reading}), "can1: interface");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kWarn);
  EXPECT_EQ(matching[0].text, "can1: interface is ERROR-PASSIVE");
  EXPECT_TRUE(has(matching[0].fix, "--bus can1"));
}

TEST(CanDoctor, an_interface_that_is_fine_passes)
{
  fakes::FakeRunner runner;
  runner.answer("ip -json -details -statistics link show can0", 0, fakes::ip_output());
  const Report report =
    InterfaceCollector(InterfaceExpectation{"can0", 500000, 4, 100}, runner, kSetup, 3.0).collect();
  BusReading reading = bus("can0");
  reading.reports = {report};
  const auto matching = find(verdicts({reading}), "can0: interface");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kPass);
  EXPECT_EQ(matching[0].text, "can0: interface ERROR-ACTIVE, bitrate 500000");
}

TEST(CanDoctor, an_interface_that_is_not_available_is_not_checked)
{
  BusReading reading = bus("can0");
  reading.reports = {Report{Level::kOk, "", Values{{"iface", "n/a (ip is not installed)"}}}};
  const auto matching = find(verdicts({reading}), "can0: interface");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kWarn);
  EXPECT_EQ(matching[0].text, "can0: interface not checked: ip is not installed");
}

TEST(CanDoctor, under_voltage_fails_and_since_boot_warns)
{
  fakes::FakeFiles files;
  fakes::FakeRunner now_runner;
  now_runner.answer("vcgencmd get_throttled", 0, "throttled=0x1\n");
  const auto now = PowerCollector(now_runner, files, 80.0, 3.0).collect();
  const auto matching = find(verdicts({bus("can0")}, now), "power");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kFail);
  EXPECT_TRUE(has(matching[0].fix, "supply"));
  fakes::FakeRunner past_runner;
  past_runner.answer("vcgencmd get_throttled", 0, "throttled=0x10000\n");
  const auto past = PowerCollector(past_runner, files, 80.0, 3.0).collect();
  EXPECT_EQ(find(verdicts({bus("can0")}, past), "power")[0].level, VerdictLevel::kWarn);
}

TEST(CanDoctor, a_machine_without_power_data_is_not_checked)
{
  fakes::FakeRunner runner;
  fakes::FakeFiles files;
  const auto system = PowerCollector(runner, files, 80.0, 3.0).collect();
  const auto matching = find(verdicts({bus("can0")}, system), "power");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kWarn);
  EXPECT_EQ(matching[0].text.rfind("power not checked", 0), 0u);
}

TEST(CanDoctor, without_the_supervisor_only_the_machine_is_checked)
{
  BusReading reading = bus("can0", {"fr"});
  reading.driver_state = "waiting";
  reading.manager = "off";
  reading.health.reset();
  const auto found = verdicts({reading}, std::nullopt, true);
  EXPECT_EQ(find(found, "can_supervisor is not running")[0].level, VerdictLevel::kWarn);
  EXPECT_TRUE(find(found, "board").empty());
  EXPECT_TRUE(find(found, "can0: driver").empty());
}

TEST(CanDoctor, the_lines_show_the_level_the_text_and_the_fix)
{
  auto lost = board("wrist", "lost");
  lost.in_state = 3.0;
  const auto lines =
    CanDoctor::lines(verdicts({with_health(bus("can1", {"wrist"}), health({lost}))}));
  bool failing = false;
  bool passing = false;
  for (const std::string & line : lines) {
    failing = failing ||
      (line.rfind("FAIL board wrist: lost", 0) == 0 && has(line, " -> "));
    passing = passing || line.rfind("PASS can1: driver active", 0) == 0;
  }
  EXPECT_TRUE(failing);
  EXPECT_TRUE(passing);
}

TEST(CanDoctor, an_active_driver_the_manager_does_not_hear_fails)
{
  auto deaf = health();
  deaf.driver_alive = false;
  const auto matching = find(verdicts({with_health(bus("can0"), deaf)}), "can0: driver");
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching[0].level, VerdictLevel::kFail);
  EXPECT_EQ(matching[0].text, "can0: driver active but sends no diagnostics");
}

}  // namespace
