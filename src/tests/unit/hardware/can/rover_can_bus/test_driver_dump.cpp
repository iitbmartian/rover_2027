// DriverDump: the text of the dump service.
#include <gtest/gtest.h>

#include <string>

#include "rover_can_bus/can_bus/report/driver_dump.hpp"

namespace
{

using rover_can_bus::DriverDump;
using rover_can_bus::DumpBoard;
using rover_can_bus::DumpInput;
using rover_can_bus::LoggedEvent;

DumpInput stopped_driver()
{
  DumpInput input;
  input.node = "can_bus_can0";
  input.state = "inactive";
  input.settings.channel = "can0";
  input.settings.trace_direction = "both";
  input.now_ns = 10000000000;
  return input;
}

bool has(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

}  // namespace

TEST(DriverDump, AnInactiveDriverShowsItsSettingsAndNoCounts)
{
  const std::string text = DriverDump::render(stopped_driver());
  EXPECT_EQ(text.rfind("can_bus_can0: inactive\n", 0), 0u) << text;
  EXPECT_TRUE(has(text, "  channel can0\n")) << text;
  EXPECT_TRUE(has(text, "  trace.boards none\n")) << text;
  EXPECT_TRUE(has(text, "  driver not running\n")) << text;
  EXPECT_FALSE(has(text, "counters:")) << text;
  EXPECT_TRUE(has(text, "boards:\n  none\n")) << text;
  EXPECT_TRUE(has(text, "recent events, newest last:\n  none\n")) << text;
}

TEST(DriverDump, ARunningDriverShowsCountsBoardsAndEvents)
{
  DumpInput input = stopped_driver();
  input.state = "active";
  input.running = true;
  input.stats.connected = true;
  input.stats.received = 12;
  input.settings.trace_boards = {"fr", "fl"};
  DumpBoard fr;
  fr.name = "fr";
  fr.node_id = 1;
  fr.counts.rx_frames = 8;
  fr.counts.refused_wrong_length = 2;
  DumpBoard fl;
  fl.name = "fl";
  fl.node_id = 2;
  fl.stopped = true;
  input.boards = {fr, fl};
  input.events = {LoggedEvent{4000000000, "bus lost", 1}, LoggedEvent{9500000000, "refused", 3}};
  const std::string text = DriverDump::render(input);
  EXPECT_TRUE(has(text, "  connected yes\n")) << text;
  EXPECT_TRUE(has(text, "  received 12\n")) << text;
  EXPECT_TRUE(has(text, "  trace.boards fr,fl\n")) << text;
  EXPECT_TRUE(has(text, "  fr (node 1): rx 8, ")) << text;
  EXPECT_TRUE(has(text, "2 wrong length")) << text;
  EXPECT_TRUE(has(text, "  fl (node 2) stopped: ")) << text;
  EXPECT_TRUE(has(text, "  6.0 s ago: bus lost\n")) << text;
  EXPECT_TRUE(has(text, "  0.5 s ago: refused (x3)\n")) << text;
  EXPECT_LT(text.find("bus lost"), text.find("refused (x3)"));
}
