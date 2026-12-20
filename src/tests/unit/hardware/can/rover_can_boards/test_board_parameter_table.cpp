// BoardParameterTable: every declared parameter of a board node has a kind, and each check refuses
// a wrong value with its reason.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/parameter_value.hpp"
#include "rover_can_boards/board/board_parameter_table.hpp"

namespace
{

using rover_can_boards::BoardParameterTable;
using rover_can_bus::ParameterEntry;
using rover_can_bus::ParameterKind;
using rclcpp::ParameterValue;

// The names a wheel board node and an ODrive axis node declare, one of each family.
const std::vector<std::string> kNames = {
  "board", "node_id", "rx_topic", "tx_topic", "health_topic", "diagnostics_topic", "rx_depth",
  "tx_depth", "diagnostics_rate", "health_period", "restart_delay", "state_topic",
  "command_topic", "state_depth", "command_depth", "accept_commands",
  "dump_service", "trace.direction", "trace.throttle", "event_log_size", "heartbeat.reply",
  "heartbeat.timeout", "heartbeat.request", "heartbeat.period", "heartbeat.value_max",
  "rx.heartbeat_reply.type", "rx.heartbeat_reply.length", "rx.heartbeat_reply.fields",
  "rx.motor1_sensors.period",
  "rx.heartbeat_reply.field.sum.offset", "rx.heartbeat_reply.field.sum.type", "tx.heartbeat.type",
  "tx.heartbeat.length", "status.field", "status.names", "ready.conditions",
  "ready.protocol.field", "ready.protocol.equals", "ready.fresh_start.status",
  "ready.fresh_start.clear", "ready.fresh_start.reason", "rx_frames", "tx_frames",
  "rx.sensors.field.motor1.encoder.scale", "rx.sensors.field.motor1.encoder.invalid",
  "rx.sensors.field.motor1.encoder.range", "rx.sensors.field.motor1.encoder.unit",
  "rx.sensors.field.motor1.encoder.mask",
  "tx.motors.field.motor1.duty.full", "tx.motors.field.motor1.duty.sign_offset",
  "tx.motors.field.seq.counter", "tx.motors.field.mode.constant", "tx.motors.safe",
  "tx.motors.at_start", "tx.estop.send_when", "tx.input_vel.unless", "tx.controller_mode.cancels",
  "tx.motors.fields"};

std::map<std::string, ParameterEntry> table()
{
  std::map<std::string, ParameterEntry> found;
  for (const ParameterEntry & entry : BoardParameterTable::build(kNames)) {
    found[entry.name] = entry;
  }
  return found;
}

std::string refusal(const std::string & name, const ParameterValue & value)
{
  return table().at(name).check(value);
}

const double kNan = std::numeric_limits<double>::quiet_NaN();

TEST(BoardParameterTable, EveryDeclaredNameHasAKindAndACheck)
{
  const auto found = table();
  EXPECT_EQ(found.size(), kNames.size());
  for (const std::string & name : kNames) {
    ASSERT_EQ(found.count(name), 1u) << name;
    EXPECT_TRUE(static_cast<bool>(found.at(name).check)) << name;
  }
}

TEST(BoardParameterTable, OnlyTheTimingsAndTheDebuggingValuesAreLive)
{
  std::vector<std::string> live;
  for (const auto & [name, entry] : table()) {
    if (entry.kind == ParameterKind::kLive) {
      live.push_back(name);
    }
  }
  const std::vector<std::string> expected = {
    "diagnostics_rate", "event_log_size", "health_period", "heartbeat.period",
    "heartbeat.timeout", "restart_delay", "trace.direction", "trace.throttle"};
  EXPECT_EQ(live, expected);  // the map keeps names in order
}

TEST(BoardParameterTable, IdsTopicsDepthsAndFrameRulesRestart)
{
  const auto found = table();
  for (const char * name :
    {"board", "node_id", "rx_topic", "command_topic", "dump_service", "rx_depth", "command_depth",
      "accept_commands", "heartbeat.reply", "heartbeat.request", "heartbeat.value_max",
      "status.names", "ready.conditions", "ready.protocol.equals", "rx_frames", "tx_frames",
      "rx.heartbeat_reply.type", "rx.motor1_sensors.period",
      "rx.sensors.field.motor1.encoder.scale", "tx.motors.safe"})
  {
    EXPECT_EQ(found.at(name).kind, ParameterKind::kRestart) << name;
  }
}

TEST(BoardParameterTable, ANameWithoutARowIsRefused)
{
  EXPECT_THROW(BoardParameterTable::build({"brake_topic"}), std::invalid_argument);
  EXPECT_THROW(BoardParameterTable::build({"rx.sensors.field.motor1.encoder.shade"}),
    std::invalid_argument);
  EXPECT_THROW(BoardParameterTable::build({"ready.protocol.colour"}), std::invalid_argument);
  EXPECT_THROW(BoardParameterTable::build({"tx.motors.speed"}), std::invalid_argument);
  EXPECT_THROW(BoardParameterTable::build({"tx.motors.period"}), std::invalid_argument);
}

TEST(BoardParameterTable, ANameAskedTwiceGivesOneEntry)
{
  EXPECT_EQ(BoardParameterTable::build({"rx_depth", "rx_depth"}).size(), 1u);
}

TEST(BoardParameterTable, ARateOrPeriodIsRefusedWhenNanZeroNegativeOrHuge)
{
  for (const char * name :
    {"diagnostics_rate", "health_period", "heartbeat.period", "heartbeat.timeout",
      "restart_delay"})
  {
    EXPECT_EQ(refusal(name, ParameterValue(0.25)), "") << name;
    EXPECT_NE(refusal(name, ParameterValue(kNan)), "") << name;
    EXPECT_NE(refusal(name, ParameterValue(-1.0)), "") << name;
    EXPECT_NE(refusal(name, ParameterValue(0.0)), "") << name;
    EXPECT_NE(refusal(name, ParameterValue(1e9)), "") << name;
    EXPECT_NE(refusal(name, ParameterValue(std::string("fast"))), "") << name;
  }
  EXPECT_NE(refusal("restart_delay", ParameterValue(-1.0)).find("restart_delay"),
    std::string::npos);
}

TEST(BoardParameterTable, TheTraceAndTheEventRingAreChecked)
{
  EXPECT_EQ(refusal("trace.direction", ParameterValue(std::string("both"))), "");
  EXPECT_EQ(refusal("trace.direction", ParameterValue(std::string("none"))), "");
  EXPECT_NE(refusal("trace.direction", ParameterValue(std::string("up"))), "");
  EXPECT_EQ(refusal("trace.throttle", ParameterValue(0.0)), "");
  EXPECT_NE(refusal("trace.throttle", ParameterValue(-0.5)), "");
  EXPECT_NE(refusal("trace.throttle", ParameterValue(kNan)), "");
  EXPECT_EQ(refusal("event_log_size", ParameterValue(int64_t{5})), "");
  EXPECT_NE(refusal("event_log_size", ParameterValue(int64_t{0})), "");
  EXPECT_NE(refusal("event_log_size", ParameterValue(int64_t{2000000})), "");
}

TEST(BoardParameterTable, TheRestartValuesOfTheNodeAreChecked)
{
  EXPECT_EQ(refusal("node_id", ParameterValue(int64_t{255})), "");
  EXPECT_NE(refusal("node_id", ParameterValue(int64_t{256})), "");
  EXPECT_NE(refusal("node_id", ParameterValue(int64_t{-1})), "");
  EXPECT_EQ(refusal("rx_depth", ParameterValue(int64_t{10})), "");
  EXPECT_NE(refusal("rx_depth", ParameterValue(int64_t{0})), "");
  EXPECT_EQ(refusal("rx_topic", ParameterValue(std::string("can/fr/rx"))), "");
  EXPECT_NE(refusal("rx_topic", ParameterValue(std::string("can fr"))), "");
  EXPECT_NE(refusal("rx_topic", ParameterValue(std::string(""))), "");
  EXPECT_NE(refusal("command_topic", ParameterValue(std::string("hw//command"))), "");
  EXPECT_NE(refusal("dump_service", ParameterValue(std::string("9dump"))), "");
  EXPECT_NE(refusal("board", ParameterValue(std::string(""))), "");
  EXPECT_NE(refusal("accept_commands", ParameterValue(int64_t{1})), "");
  EXPECT_EQ(refusal("accept_commands", ParameterValue(true)), "");
  EXPECT_NE(refusal("heartbeat.value_max", ParameterValue(int64_t{-1})), "");
}

TEST(BoardParameterTable, TheFrameAndFieldRulesAreChecked)
{
  EXPECT_EQ(refusal("rx.heartbeat_reply.type", ParameterValue(int64_t{6})), "");
  EXPECT_NE(refusal("rx.heartbeat_reply.type", ParameterValue(int64_t{300})), "");
  EXPECT_NE(refusal("tx.heartbeat.length", ParameterValue(int64_t{9})), "");
  const std::string period = "rx.motor1_sensors.period";
  EXPECT_EQ(refusal(period, ParameterValue(0.01)), "");
  EXPECT_EQ(refusal(period, ParameterValue(0.0)), "");  // not periodic: published at once
  EXPECT_NE(refusal(period, ParameterValue(-0.01)), "");
  EXPECT_NE(refusal(period, ParameterValue(kNan)), "");
  const std::string type = "rx.heartbeat_reply.field.sum.type";
  EXPECT_EQ(refusal(type, ParameterValue(std::string("uint16"))), "");
  EXPECT_NE(refusal(type, ParameterValue(std::string("uint7"))), "");
  EXPECT_NE(refusal("rx.heartbeat_reply.field.sum.offset", ParameterValue(int64_t{8})), "");
  EXPECT_NE(refusal("rx.sensors.field.motor1.encoder.scale", ParameterValue(0.0)), "");
  EXPECT_NE(refusal("rx.sensors.field.motor1.encoder.scale", ParameterValue(kNan)), "");
  EXPECT_EQ(refusal("rx.sensors.field.motor1.encoder.scale", ParameterValue(-0.001)), "");
  EXPECT_NE(refusal("tx.motors.field.motor1.duty.full", ParameterValue(-255.0)), "");
  EXPECT_NE(refusal("rx.sensors.field.motor1.encoder.range", ParameterValue(int64_t{0})), "");
  EXPECT_EQ(refusal("rx.sensors.field.motor1.encoder.mask", ParameterValue(int64_t{0x3F})), "");
  EXPECT_NE(refusal("rx.sensors.field.motor1.encoder.mask", ParameterValue(int64_t{0})), "");
  EXPECT_NE(refusal("rx.sensors.field.motor1.encoder.mask", ParameterValue(int64_t{1} << 33)), "");
  EXPECT_NE(refusal("tx.motors.field.motor1.duty.sign_offset", ParameterValue(int64_t{-1})), "");
  EXPECT_EQ(refusal("tx.motors.field.seq.counter",
    ParameterValue(std::vector<int64_t>{1, 255})), "");
  EXPECT_NE(refusal("tx.motors.field.seq.counter",
    ParameterValue(std::vector<int64_t>{5, 2})), "");
  EXPECT_NE(refusal("tx.motors.field.seq.counter", ParameterValue(std::vector<int64_t>{1})), "");
  EXPECT_EQ(refusal("tx.motors.safe", ParameterValue(std::vector<int64_t>{0, 0, 0, 0})), "");
  EXPECT_NE(refusal("tx.motors.safe", ParameterValue(std::vector<int64_t>{0, 256})), "");
  EXPECT_NE(refusal("tx.motors.at_start", ParameterValue(std::string("no"))), "");
}

TEST(BoardParameterTable, TheReadyRulesAreChecked)
{
  EXPECT_EQ(refusal("ready.protocol.equals", ParameterValue(int64_t{1})), "");
  EXPECT_NE(refusal("ready.protocol.equals", ParameterValue(1.5)), "");
  EXPECT_NE(refusal("ready.fresh_start.reason", ParameterValue(std::string(""))), "");
  EXPECT_EQ(refusal("ready.fresh_start.clear", ParameterValue(false)), "");
  EXPECT_NE(refusal("ready.fresh_start.clear", ParameterValue(std::string("yes"))), "");
}

TEST(BoardParameterTable, ARefusalNamesTheParameter)
{
  EXPECT_NE(refusal("rx_depth", ParameterValue(int64_t{0})).find("rx_depth"), std::string::npos);
  EXPECT_NE(refusal("tx.motors.safe", ParameterValue(std::vector<int64_t>{999}))
    .find("tx.motors.safe"), std::string::npos);
}

}  // namespace
