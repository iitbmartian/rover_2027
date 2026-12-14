#include <gtest/gtest.h>

#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "rover_can_bus/board_rules/bus_map.hpp"
#include "rover_can_bus/can_bus/bus_settings.hpp"

namespace
{

using rover_can_bus::BusMap;
using rover_can_bus::ClassSpec;
using rover_can_bus::DeviceSpec;
using rover_can_bus::Kind;
using rover_can_bus::MessageSpec;
using rover_can_bus::DriverSettings;

constexpr int kShift = 5;

std::vector<ClassSpec> classes()
{
  const MessageSpec drive{"drive_pwm", 8, "command", 2, {0, 0}, true};
  const MessageSpec heartbeat{"heartbeat", 2, "command", 2, {}, true};
  const MessageSpec estop{"estop", 3, "stop", 0, {}, true};
  const MessageSpec velocity{"input_vel", 13, "command", 4, {1, 2, 3, 255}, false};
  return {{"wheel", {drive, heartbeat, estop}}, {"odrive", {velocity}}};
}

std::vector<DeviceSpec> devices()
{
  return {{"fr", 1, "wheel", 1}, {"elbow", 7, "odrive", 1}};
}

// The message names the parameter at fault.
template<typename F>
void expect_names(F && make, const std::string & parameter)
{
  try {
    make();
    ADD_FAILURE() << "accepted, expected an error on " << parameter;
  } catch (const std::invalid_argument & error) {
    EXPECT_EQ(std::string(error.what()).rfind(parameter + ":", 0), 0u) << error.what();
  }
}

TEST(BusMap, FindsOnlyWhatTheClassListsForTheBoard)
{
  const BusMap map(kShift, classes(), devices());
  ASSERT_NE(map.find(1, 8), nullptr);
  EXPECT_EQ(map.find(1, 8)->kind, Kind::kCommand);
  EXPECT_EQ(map.find(1, 8)->length, 2);
  ASSERT_NE(map.find(1, 3), nullptr);
  EXPECT_EQ(map.find(1, 3)->kind, Kind::kStop);
  EXPECT_EQ(map.find(1, 13), nullptr);  // a type of another class
  EXPECT_EQ(map.find(2, 8), nullptr);   // no such board
  EXPECT_EQ(map.node_ids(), (std::vector<uint16_t>{1, 7}));
}

TEST(BusMap, MakesASafeRulePerBoardAndSafeMessage)
{
  const BusMap map(kShift, classes(), devices());
  ASSERT_EQ(map.safe_rules().size(), 2u);
  const auto & drive = map.safe_rules()[0];
  EXPECT_EQ(drive.safe.id, (1 << kShift) | 8);
  EXPECT_EQ(drive.safe.length, 2);
  EXPECT_TRUE(drive.at_start);
  const auto & velocity = map.safe_rules()[1];
  EXPECT_EQ(velocity.safe.id, (7 << kShift) | 13);
  EXPECT_EQ(velocity.safe.length, 4);
  EXPECT_EQ(velocity.safe.data[3], 255);
  EXPECT_FALSE(velocity.at_start);
}

// Messages change with the electronics: names, types and lengths are only what the file says.
TEST(BusMap, TakesAMadeUpClassAndMessage)
{
  const MessageSpec spin{"flux_spin", 21, "command", 3, {9, 8, 7}, true};
  const MessageSpec zap{"zap", 30, "event", 5, {}, true};
  const BusMap map(kShift, {{"gizmo", {spin, zap}}}, {{"widget", 33, "gizmo", 1}});
  ASSERT_NE(map.find(33, 21), nullptr);
  EXPECT_EQ(map.find(33, 21)->kind, Kind::kCommand);
  EXPECT_EQ(map.find(33, 21)->length, 3);
  ASSERT_NE(map.find(33, 30), nullptr);
  EXPECT_EQ(map.find(33, 30)->kind, Kind::kEvent);
  EXPECT_EQ(map.find(33, 30)->length, 5);
  ASSERT_EQ(map.safe_rules().size(), 1u);
  EXPECT_EQ(map.safe_rules()[0].safe.id, (33 << kShift) | 21);
  EXPECT_EQ(map.safe_rules()[0].safe.data[0], 9);
  EXPECT_EQ(map.safe_rules()[0].safe.data[2], 7);
}

TEST(BusMap, RefusesABadMessageAndNamesTheParameter)
{
  const auto with = [](auto && change, const std::string & parameter) {
      auto bad = classes();
      change(bad[0].tx[0]);
      expect_names([&] {BusMap(kShift, bad, devices());}, "class.wheel.drive_pwm." + parameter);
    };
  with([](MessageSpec & m) {m.type = -1;}, "type");
  with([](MessageSpec & m) {m.type = 32;}, "type");
  with([](MessageSpec & m) {m.kind = "comand";}, "kind");
  with([](MessageSpec & m) {m.kind = "event";}, "safe");
  with([](MessageSpec & m) {m.length = 9;}, "length");
  with([](MessageSpec & m) {m.length = -1;}, "length");
  with([](MessageSpec & m) {m.safe = {0};}, "safe");
  with([](MessageSpec & m) {m.safe = {0, 256};}, "safe");
  with([](MessageSpec & m) {m.safe = {-1, 0};}, "safe");
}

TEST(BusMap, RefusesATypeUsedTwiceInAClass)
{
  auto bad = classes();
  bad[0].tx[1].type = bad[0].tx[0].type;
  expect_names([&] {BusMap(kShift, bad, devices());}, "class.wheel.heartbeat.type");
}

// Every value a driver reads from its parameters, as configs/can holds them.
DriverSettings complete_settings()
{
  DriverSettings s;
  s.channel = "can0";
  s.bitrate = 500000;
  s.restart_ms = 100;
  s.txqueuelen = 4;
  s.id_shift = 5;
  s.command_timeout = 0.2;
  s.reconnect_period = 0.5;
  s.rx_buffer = 4194304;
  s.rx_batch = 64;
  s.rx_depth = 1000;
  s.tx_depth = 1;
  s.rx_topic = "can/{device}/rx";
  s.tx_topic = "can/{device}/tx";
  s.event_queue = 256;
  s.silent_after = 0.5;
  s.diagnostics_rate = 2.0;
  s.diagnostics_depth = 10;
  s.retry_pause = 0.0002;
  s.retry_for = 0.02;
  s.report_every = 1.0;
  s.safe_retry_every = 0.1;
  s.receive_wait = 0.05;
  s.link_wait = 0.01;
  s.send_tick_min = 0.001;
  s.send_tick_max = 0.01;
  s.heartbeat_tick = 0.01;
  s.warn_period = 1.0;
  s.restart_delay = 0.5;
  s.stats_rate = 2.0;
  s.stats_depth = 10;
  s.event_log_size = 100;
  s.trace_direction = "both";
  s.trace_throttle = 1.0;
  return s;
}

TEST(DriverSettings, NamesTheTopicsOfABoard)
{
  const DriverSettings settings = complete_settings();
  EXPECT_EQ(rover_can_bus::topic_of(settings.rx_topic, "fr"), "can/fr/rx");
  EXPECT_EQ(rover_can_bus::topic_of(settings.tx_topic, "shoulder"), "can/shoulder/tx");
}

TEST(BusMap, RefusesBadDevices)
{
  const auto with = [](auto && change, const std::string & parameter) {
      auto bad = devices();
      change(bad);
      expect_names([&] {BusMap(kShift, classes(), bad);}, parameter);
    };
  with([](auto & d) {d.clear();}, "devices");
  with([](auto & d) {d[1].name = "fr";}, "devices");
  with([](auto & d) {d[1].name = "Elbow/1";}, "devices");
  with([](auto & d) {d[1].tx_depth = 0;}, "device.elbow.tx_depth");
  with([](auto & d) {d[1].node_id = 1;}, "device.elbow.node_id");
  with([](auto & d) {d[1].node_id = 64;}, "device.elbow.node_id");  // 6 bits with a shift of 5
  with([](auto & d) {d[1].node_id = -1;}, "device.elbow.node_id");
  with([](auto & d) {d[1].board_class = "arm";}, "device.elbow.class");
}

// cancels names messages of the class, also later ones, and becomes ids of the same board.
TEST(BusMap, ExpandsCancelsToTheIdsOfEachBoard)
{
  const MessageSpec halt{"halt", 3, "stop", 0, {}, true, {"spin", "creep"}};
  const MessageSpec spin{"spin", 13, "command", 1, {0}, false};
  const MessageSpec creep{"creep", 12, "command", 1, {}, true};
  const BusMap map(kShift, {{"gizmo", {halt, spin, creep}}},
    {{"a", 1, "gizmo", 1}, {"b", 2, "gizmo", 1}});
  const auto id = [](int node, int type) {return static_cast<uint16_t>((node << kShift) | type);};
  const std::map<uint16_t, std::vector<uint16_t>> expected{
    {id(1, 3), {id(1, 13), id(1, 12)}}, {id(2, 3), {id(2, 13), id(2, 12)}}};
  EXPECT_EQ(map.cancels(), expected);
}

TEST(BusMap, RefusesCancelsOfAMessageTheClassDoesNotHave)
{
  auto bad = classes();
  bad[0].tx[0].cancels = {"input_vel"};  // a message of another class
  expect_names([&] {BusMap(kShift, bad, devices());}, "class.wheel.drive_pwm.cancels");
}

TEST(DriverSettings, CompleteSettingsPass)
{
  EXPECT_NO_THROW(rover_can_bus::check_settings(complete_settings()));
}

TEST(DriverSettings, RefusesABadValueAndNamesTheParameter)
{
  const auto with = [](auto && change, const std::string & parameter) {
      DriverSettings bad = complete_settings();
      change(bad);
      expect_names([&] {rover_can_bus::check_settings(bad);}, parameter);
    };
  with([](DriverSettings & s) {s.channel = "";}, "channel");
  with([](DriverSettings & s) {s.id_shift = 2;}, "id_shift");
  with([](DriverSettings & s) {s.id_shift = 9;}, "id_shift");
  with([](DriverSettings & s) {s.command_timeout = 0.0;}, "command_timeout");
  with([](DriverSettings & s) {s.rx_priority = 100;}, "rx_priority");
  with([](DriverSettings & s) {s.rx_depth = 0;}, "rx_depth");
  with([](DriverSettings & s) {s.rx_cpus = {-1};}, "rx_cpus");
  with([](DriverSettings & s) {s.tx_cpus = {0, 0};}, "tx_cpus");
  with([](DriverSettings & s) {s.tx_topic = "can/tx";}, "tx_topic");
  with([](DriverSettings & s) {s.rx_topic = "can/{device}/{device}";}, "rx_topic");
  with([](DriverSettings & s) {s.tx_topic = s.rx_topic;}, "tx_topic");
  with([](DriverSettings & s) {s.diagnostics_rate = -1.0;}, "diagnostics_rate");
}

}  // namespace
