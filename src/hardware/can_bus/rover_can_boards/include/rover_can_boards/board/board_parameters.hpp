// The parameters of a board node, read through rover_can_bus's ParameterReader and checked. Needs
// rclcpp. A value that is not set throws std::invalid_argument naming it and the file of
// configs/can that holds it.
//
// What a node reads:
//   board, node_id, rx_topic, tx_topic, health_topic, diagnostics_topic, rx_depth, tx_depth,
//   diagnostics_rate, health_period, restart_delay
//   heartbeat.reply, heartbeat.timeout, and for a board that is asked: heartbeat.request,
//   heartbeat.period, heartbeat.value_max
//   rx.<reply>.type, rx.<reply>.length, rx.<reply>.fields and rx.<reply>.field.<name>.offset and
//   .type for each of them; tx.<request>.type, .length and .field.first / .field.second .offset and
//   .type
//   status.field, status.names (the name of bit 0, 1, ...)
//   ready.conditions and, for each, ready.<name>.field and .equals (unset: not checked), or
//   .status and .clear, and .reason
//   state_topic, command_topic, bench_command_topic, bench_release_topic, brake_topic, state_depth, command_depth, accept_commands
//   dump_service, trace.direction, trace.throttle, event_log_size
//   rx_frames and tx_frames, the data frames; for each, <side>.<frame>.type, .length, .fields and
//   .field.<name>.offset and .type, and where the frame or field has it: .field.<name>.scale,
//   .full, .invalid, .range, .sign_offset, .counter (first, last), .constant, .unit; tx frames
//   .send_when, .unless, .safe, .at_start, .cancels
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_can_boards/codec/frame_rules.hpp"
#include "rover_can_boards/heartbeat/heartbeat_check.hpp"
#include "rover_can_bus/codec/codec.hpp"
#include "rover_can_bus/parameters/parameter_reader.hpp"

namespace rover_can_boards
{

// One field of a frame, by name.
struct NamedField
{
  std::string name;
  rover_can_bus::codec::Field field;
};

// One frame of the heartbeat: its type, its length and its fields.
struct FrameSpec
{
  std::string name;
  uint8_t type = 0;
  int length = 0;
  std::vector<NamedField> fields;
};

// Everything one board node reads.
struct BoardSettings
{
  std::string board;
  int64_t node_id = 0;
  std::string rx_topic;
  std::string tx_topic;
  std::string health_topic;
  std::string diagnostics_topic;
  std::string state_topic;
  std::string command_topic;
  std::string bench_command_topic;  // the Bench's commands, which win over command_topic
  std::string bench_release_topic;  // std_msgs/Empty: the Bench hands the board back
  std::string brake_topic;
  int64_t rx_depth = 0;
  int64_t tx_depth = 0;
  double diagnostics_rate = 0.0;  // Hz
  double health_period = 0.0;     // s between two health reports when nothing changes
  double restart_delay = 0.0;     // s from the first change of a restart parameter to the restart
  int64_t state_depth = 0;
  int64_t command_depth = 0;
  std::string dump_service;       // std_srvs/Trigger that answers with the node's state as text
  std::string trace_direction;    // rx, tx, both or none: the frames logged under the rx/tx loggers
  double trace_throttle = 0.0;    // s between two traced frames of one direction
  int64_t event_log_size = 0;     // events the dump keeps
  bool accept_commands = false;   // true: the node encodes hw/<board>/command
  std::vector<FrameRule> rx_frames;  // the data frames the board sends
  std::vector<FrameRule> tx_frames;  // the data frames the board is sent
  FrameSpec request;              // the heartbeat request, empty name: the board sends it unasked
  FrameSpec reply;
  double period = 0.0;            // s between two requests
  int64_t value_max = 0;          // the numbers of a request are drawn from 0 to this
  HeartbeatRules rules;
};

// Example (inside the node's constructor):
//   BoardParameters parameters(*this);
//   const BoardSettings & settings = parameters.settings();
//   HeartbeatCheck check(settings.rules);
class BoardParameters
{
public:
  // Throws std::invalid_argument whose message starts with the parameter name.
  explicit BoardParameters(rclcpp::Node & node);

  const BoardSettings & settings() const {return settings_;}

  // Every parameter name the node asked for, for the table of LiveParameters.
  const std::vector<std::string> & names() const {return reader_.names();}

private:
  template<typename T>
  T required(const std::string & name, const std::string & description)
  {
    return reader_.required<T>(name, description, "boards.yaml");
  }

  template<typename T>
  std::optional<T> optional(const std::string & name, const std::string & description)
  {
    return reader_.optional<T>(name, description);
  }

  void read_node();
  void read_heartbeat();
  FrameSpec read_frame(
    const std::string & side, const std::string & name, const std::vector<std::string> & fields);
  NamedField read_field(const std::string & prefix, const std::string & name);
  std::vector<FrameRule> read_rules(const std::string & side);
  FrameRule read_rule(const std::string & side, const std::string & name);
  FieldRule read_field_rule(const std::string & prefix, const NamedField & named, int length);
  void read_status();
  void read_ready();
  std::string field_of(const std::string & parameter, const std::string & reference) const;

  rover_can_bus::ParameterReader reader_;
  BoardSettings settings_;
};

}  // namespace rover_can_boards
