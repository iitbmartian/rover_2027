// DirectRows: the machine checks of `rover can doctor` when no supervisor answers.
#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "fakes/fake_machine.hpp"
#include "rover_can_bus/can_doctor/can_doctor.hpp"
#include "rover_can_bus/can_doctor/direct_rows.hpp"

namespace
{

using fakes::FakeFiles;
using fakes::FakeRunner;
using fakes::IpOptions;
using rover_can_bus::doctor::CanDoctor;
using rover_can_bus::doctor::DirectRows;
using rover_can_bus::supervisor::BusWatch;
using rover_can_bus::supervisor::CollectorOptions;

const char kPrefix[] = "can_supervisor: ";

std::vector<BusWatch> watches()
{
  BusWatch can0;
  can0.bus = "can0";
  can0.interface = "can0";
  can0.boards = {"fr", "fl"};
  can0.bitrate = 500000;
  can0.txqueuelen = 4;
  can0.restart_ms = 100;
  BusWatch can1 = can0;
  can1.bus = "can1";
  can1.interface = "can1";
  can1.boards = {"wrist"};
  return {can0, can1};
}

CollectorOptions options()
{
  CollectorOptions given;
  given.setup_command = "sudo setup_can.sh";
  given.command_limit = 3.0;
  given.flat_after = 5.0;
  given.log_lines = 5;
  given.log_window = 60.0;
  given.temperature_warn = 80.0;
  given.irq_priority = 85;
  return given;
}

std::vector<rover_can_bus::supervisor::Row> rows(FakeRunner & runner)
{
  FakeFiles files;
  return DirectRows(watches(), options(), runner, files).rows();
}

TEST(DirectRows, every_bus_and_the_machine_get_a_row_and_the_boards_are_unknown)
{
  FakeRunner runner;
  std::vector<std::string> names;
  for (const auto & row : rows(runner)) {
    names.push_back(row.name.substr(std::string(kPrefix).size()));
  }
  ASSERT_GE(names.size(), 2u);
  EXPECT_EQ(names.front(), "bus can0");
  EXPECT_NE(std::find(names.begin(), names.end(), "bus can1"), names.end());
  EXPECT_NE(std::find(names.begin(), names.end(), "board fr"), names.end());
  EXPECT_EQ(names[names.size() - 2], "system");
  EXPECT_EQ(names.back(), "overall");
}

TEST(DirectRows, the_doctor_checks_the_interface_and_says_the_supervisor_was_not_there)
{
  FakeRunner runner;
  IpOptions given;
  given.bitrate = 250000;
  runner.answer("ip -json -details -statistics link show can0", 0, fakes::ip_output(given));
  const auto found = CanDoctor("can_supervisor").verdicts(rows(runner), true);
  bool interface_named = false;
  bool not_running = false;
  bool board = false;
  for (const auto & verdict : found) {
    interface_named = interface_named ||
      (verdict.text.rfind("can0: interface", 0) == 0 &&
      verdict.text.find("bitrate is 250000") != std::string::npos);
    not_running = not_running || verdict.text.rfind("can_supervisor is not running", 0) == 0;
    board = board || verdict.text.rfind("board ", 0) == 0;
  }
  EXPECT_TRUE(interface_named);
  EXPECT_TRUE(not_running);
  EXPECT_FALSE(board);
  EXPECT_EQ(CanDoctor::exit_code(found), 0);  // a warning is no failure
}

}  // namespace
