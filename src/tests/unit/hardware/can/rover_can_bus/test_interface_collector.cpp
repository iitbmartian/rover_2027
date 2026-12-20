// InterfaceCollector: the kernel's view of one CAN interface, and whether it matches configs/.
#include <gtest/gtest.h>

#include <string>
#include <utility>
#include <vector>

#include "fakes/fake_machine.hpp"
#include "rover_can_bus/can_supervisor/collectors/machine/interface_collector.hpp"

namespace
{

using fakes::FakeRunner;
using fakes::IpOptions;
using fakes::ip_output;
using rover_can_bus::supervisor::InterfaceCollector;
using rover_can_bus::supervisor::InterfaceExpectation;
using rover_can_bus::supervisor::Level;
using rover_can_bus::supervisor::Report;
using rover_can_bus::supervisor::Values;

const InterfaceExpectation kExpected{"can0", 500000, 4, 100};
const char kIp[] = "ip -json -details -statistics link show can0";
const char kTc[] = "tc -json -statistics qdisc show dev can0";
const char kSetup[] = "sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh";

Report collect(const IpOptions & given = IpOptions(), const std::string & tc = "")
{
  FakeRunner runner;
  runner.answer(kIp, 0, ip_output(given));
  if (!tc.empty()) {
    runner.answer(kTc, 0, tc);
  }
  return InterfaceCollector(kExpected, runner, kSetup, 3.0).collect();
}

TEST(InterfaceCollector, a_matching_interface_is_ok_and_shows_its_numbers)
{
  IpOptions given;
  given.bus_error = 3;
  given.error_warning = 1;
  const Report report = collect(given);
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(report.values.text("iface_state"), "ERROR-ACTIVE");
  EXPECT_EQ(report.values.text("iface_bitrate"), "500000");
  EXPECT_EQ(report.values.text("iface_sample_point"), "0.875");
  EXPECT_EQ(report.values.text("iface_restart_ms"), "100");
  EXPECT_EQ(report.values.text("iface_bus_error"), "3");
  EXPECT_EQ(report.values.text("iface_error_warning"), "1");
  EXPECT_EQ(report.values.text("iface_rx_packets"), "125");
  EXPECT_EQ(report.values.text("iface_rx_dropped"), "2");
  EXPECT_EQ(report.values.text("iface_tx_packets"), "100");
  EXPECT_EQ(report.values.text("iface_berr_tx"), "0");
}

TEST(InterfaceCollector, the_qdisc_drops_come_from_tc_when_it_answers)
{
  const std::string tc = R"([{"kind": "pfifo_fast", "drops": 7}])";
  EXPECT_EQ(collect(IpOptions(), tc).values.text("iface_qdisc_drops"), "7");
}

TEST(InterfaceCollector, a_bitrate_that_differs_from_configs_names_the_fix)
{
  IpOptions given;
  given.bitrate = 250000;
  const Report report = collect(given);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(report.text, "can0 bitrate is 250000, configs say 500000: run " + std::string(kSetup));
}

TEST(InterfaceCollector, a_short_txqueuelen_and_restart_ms_are_found_too)
{
  IpOptions given;
  given.txqlen = 1000;
  given.restart_ms = 0;
  const Report report = collect(given);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_NE(report.text.find("txqueuelen is 1000, configs say 4"), std::string::npos);
  EXPECT_NE(report.text.find("restart_ms is 0, configs say 100"), std::string::npos);
  std::size_t count = 0;
  for (std::size_t at = report.text.find(kSetup); at != std::string::npos;
    at = report.text.find(kSetup, at + 1))
  {
    ++count;
  }
  EXPECT_EQ(count, 1u);
}

TEST(InterfaceCollector, an_interface_that_is_down_is_a_warning_with_the_fix)
{
  IpOptions given;
  given.flags = {"NOARP"};
  const Report report = collect(given);
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(report.text, "can0 is down: run " + std::string(kSetup));
}

TEST(InterfaceCollector, can_states)
{
  const std::vector<std::pair<std::string, Level>> cases{
    {"ERROR-ACTIVE", Level::kOk}, {"ERROR-WARNING", Level::kWarn},
    {"ERROR-PASSIVE", Level::kWarn}, {"BUS-OFF", Level::kError}, {"STOPPED", Level::kWarn}};
  for (const auto & [state, level] : cases) {
    IpOptions given;
    given.state = state;
    const Report report = collect(given);
    EXPECT_EQ(report.level, level) << state;
    if (level != Level::kOk) {
      EXPECT_NE(report.text.find(state), std::string::npos) << state;
    }
  }
}

TEST(InterfaceCollector, a_rising_bus_off_count_is_named)
{
  IpOptions first;
  first.bus_off = 1;
  FakeRunner runner;
  runner.answer(kIp, 0, ip_output(first));
  InterfaceCollector collector(kExpected, runner, kSetup, 3.0);
  EXPECT_EQ(collector.collect().level, Level::kOk);  // the first reading is the starting point
  IpOptions later;
  later.bus_off = 3;
  runner.answer(kIp, 0, ip_output(later));
  const Report report = collector.collect();
  EXPECT_EQ(report.level, Level::kWarn);
  EXPECT_EQ(report.text, "can0 went bus off 2 times since the last look");
}

TEST(InterfaceCollector, no_ip_command_is_not_available_not_a_problem)
{
  FakeRunner runner;
  const Report report = InterfaceCollector(kExpected, runner, kSetup, 3.0).collect();
  EXPECT_EQ(report.level, Level::kOk);
  EXPECT_EQ(report.values, (Values{{"iface", "n/a (ip is not installed)"}}));
}

TEST(InterfaceCollector, a_missing_interface_is_not_available)
{
  FakeRunner runner;
  runner.answer(kIp, 1, "Device \"can0\" does not exist.");
  const Report report = InterfaceCollector(kExpected, runner, kSetup, 3.0).collect();
  EXPECT_EQ(report.level, Level::kOk);
  const Values expected{{"iface", "n/a (interface can0 does not exist on this machine)"}};
  EXPECT_EQ(report.values, expected);
}

TEST(InterfaceCollector, output_that_is_not_json_is_not_available)
{
  FakeRunner runner;
  runner.answer(kIp, 0, "not json");
  const Report report = InterfaceCollector(kExpected, runner, kSetup, 3.0).collect();
  const Values expected{{"iface", "n/a (ip printed something this collector cannot read)"}};
  EXPECT_EQ(report.values, expected);
}

}  // namespace
