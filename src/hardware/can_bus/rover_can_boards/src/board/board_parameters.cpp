#include "rover_can_boards/board/board_parameters.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>
#include <string>
#include <vector>

#include "rover_can_boards/debug/board_trace.hpp"

namespace rover_can_boards
{

namespace
{

namespace codec = rover_can_bus::codec;

constexpr int64_t kMaxLength = 8;
constexpr int64_t kMaxValue = 2147483647;

[[noreturn]] void refuse(const std::string & parameter, const std::string & why)
{
  throw std::invalid_argument(parameter + ": " + why);
}

void above_zero(const std::string & parameter, double value)
{
  if (!(value > 0.0 && std::isfinite(value) && value <= 1e6)) {
    refuse(parameter, "must be above 0");
  }
}

void in_range(const std::string & parameter, int64_t value, int64_t low, int64_t high)
{
  if (value < low || value > high) {
    refuse(
      parameter, std::to_string(value) + " is not in " + std::to_string(low) + " to " +
      std::to_string(high));
  }
}

}  // namespace

BoardParameters::BoardParameters(rclcpp::Node & node)
: reader_(node)
{
  read_node();
  read_heartbeat();
  read_status();
  read_ready();
  settings_.rx_frames = read_rules("rx");
  settings_.tx_frames = read_rules("tx");
}

void BoardParameters::read_node()
{
  BoardSettings & s = settings_;
  s.board = required<std::string>("board", "name of the board");
  s.node_id = required<int64_t>("node_id", "board on the bus");
  in_range("node_id", s.node_id, 0, 255);
  s.rx_topic = required<std::string>("rx_topic", "topic of the board's frames");
  s.tx_topic = required<std::string>("tx_topic", "topic of the frames for the board");
  s.health_topic = required<std::string>("health_topic", "topic of the board's heartbeat verdict");
  s.diagnostics_topic = required<std::string>("diagnostics_topic", "topic of diagnostics");
  s.rx_depth = required<int64_t>("rx_depth", "history of the rx topic");
  in_range("rx_depth", s.rx_depth, 1, kMaxValue);
  s.tx_depth = required<int64_t>("tx_depth", "history of the tx topic");
  in_range("tx_depth", s.tx_depth, 1, kMaxValue);
  s.diagnostics_rate = required<double>("diagnostics_rate", "Hz");
  above_zero("diagnostics_rate", s.diagnostics_rate);
  s.health_period = required<double>("health_period", "s between two health reports");
  above_zero("health_period", s.health_period);
  s.restart_delay = required<double>("restart_delay", "s before a changed restart parameter acts");
  above_zero("restart_delay", s.restart_delay);
  s.state_topic = required<std::string>("state_topic", "topic of the board's state");
  s.command_topic = required<std::string>("command_topic", "topic of the board's commands");
  s.bench_command_topic = optional<std::string>(
    "bench_command_topic", "topic of the Bench's commands, which win over command_topic")
    .value_or("hw/" + s.board + "/bench_command");
  s.bench_release_topic = optional<std::string>(
    "bench_release_topic", "std_msgs/Empty: the Bench hands the board back")
    .value_or("hw/" + s.board + "/bench_release");
  s.brake_topic = required<std::string>("brake_topic", "topic of the brake");
  s.state_depth = required<int64_t>("state_depth", "history of the state topic");
  in_range("state_depth", s.state_depth, 1, kMaxValue);
  s.command_depth = required<int64_t>("command_depth", "history of the command topic");
  in_range("command_depth", s.command_depth, 1, kMaxValue);
  s.accept_commands = required<bool>("accept_commands", "true: the node encodes commands");
  s.dump_service = required<std::string>("dump_service", "service that answers with the state");
  s.trace_direction = required<std::string>("trace.direction", "rx, tx, both or none");
  if (!BoardTrace::valid_direction(s.trace_direction)) {
    refuse("trace.direction", "'" + s.trace_direction + "' is not rx, tx, both or none");
  }
  s.trace_throttle = required<double>("trace.throttle", "s between two traced frames");
  if (!(s.trace_throttle >= 0.0 && std::isfinite(s.trace_throttle) && s.trace_throttle <= 1e6)) {
    refuse("trace.throttle", "must be 0 or above");
  }
  s.event_log_size = required<int64_t>("event_log_size", "events the dump keeps");
  in_range("event_log_size", s.event_log_size, 1, kMaxValue);
}

std::vector<FrameRule> BoardParameters::read_rules(const std::string & side)
{
  std::vector<FrameRule> rules;
  const auto names = optional<std::vector<std::string>>(
    side + "_frames", "the data frames of the " + side + " side");
  for (const std::string & name : names.value_or(std::vector<std::string>())) {
    rules.push_back(read_rule(side, name));
  }
  return rules;
}

FrameRule BoardParameters::read_rule(const std::string & side, const std::string & name)
{
  const std::string prefix = side + "." + name;
  const std::vector<std::string> fields = optional<std::vector<std::string>>(
    prefix + ".fields", "fields of the frame").value_or(std::vector<std::string>());
  const FrameSpec spec = read_frame(side, name, fields);
  FrameRule rule;
  rule.name = name;
  rule.type = spec.type;
  rule.length = spec.length;
  for (const NamedField & named : spec.fields) {
    rule.fields.push_back(read_field_rule(prefix, named, spec.length));
  }
  if (side == "rx") {
    return rule;
  }
  rule.send_when = optional<std::string>(prefix + ".send_when", "bool that sends it").value_or("");
  rule.unless = optional<std::vector<std::string>>(
    prefix + ".unless", "fields that hold it back").value_or(std::vector<std::string>());
  rule.cancels = optional<std::vector<std::string>>(
    prefix + ".cancels", "frames whose safe frame it stops").value_or(std::vector<std::string>());
  rule.at_start = optional<bool>(prefix + ".at_start", "false: safe after use").value_or(true);
  for (const int64_t byte : optional<std::vector<int64_t>>(
      prefix + ".safe", "bytes of the safe frame").value_or(std::vector<int64_t>()))
  {
    in_range(prefix + ".safe", byte, 0, 255);
    rule.safe.push_back(static_cast<int>(byte));
  }
  if (!rule.safe.empty() && static_cast<int>(rule.safe.size()) != rule.length) {
    refuse(prefix + ".safe", "the safe frame has to be " + std::to_string(spec.length) + " bytes");
  }
  if (!rule.send_when.empty() && !rule.fields.empty()) {
    refuse(prefix + ".send_when", "a frame that is sent by a flag has no fields");
  }
  return rule;
}

FieldRule BoardParameters::read_field_rule(
  const std::string & prefix, const NamedField & named, int length)
{
  const std::string key = prefix + ".field." + named.name;
  FieldRule rule;
  rule.name = named.name;
  rule.field = named.field;
  rule.scale = optional<double>(key + ".scale", "value = raw * scale").value_or(1.0);
  if (!(rule.scale != 0.0 && std::isfinite(rule.scale))) {
    refuse(key + ".scale", "must be a number other than 0");
  }
  rule.full = optional<double>(key + ".full", "the raw value at 1.0");
  if (rule.full && !(*rule.full > 0.0 && std::isfinite(*rule.full))) {
    refuse(key + ".full", "must be above 0");
  }
  if (const auto invalid = optional<int64_t>(key + ".invalid", "the raw value of unknown")) {
    rule.invalid = static_cast<double>(*invalid);
  }
  if (const auto range = optional<int64_t>(key + ".range", "the value wraps at this")) {
    in_range(key + ".range", *range, 1, kMaxValue * 4);
    rule.range = static_cast<double>(*range);
  }
  if (const auto sign = optional<int64_t>(key + ".sign_offset", "byte of the direction")) {
    in_range(key + ".sign_offset", *sign, 0, length - 1);
    rule.sign_offset = static_cast<int>(*sign);
  }
  if (const auto counter = optional<std::vector<int64_t>>(key + ".counter", "first and last")) {
    if (counter->size() != 2 || (*counter)[0] > (*counter)[1] || (*counter)[0] < 0) {
      refuse(key + ".counter", "must be [first, last] with first not above last");
    }
    codec::Data data{};
    if (!codec::encode(data, rule.field, static_cast<double>((*counter)[1]))) {
      refuse(key + ".counter", "the last number does not fit the field");
    }
    rule.counter = std::make_pair(static_cast<int>((*counter)[0]), static_cast<int>((*counter)[1]));
  }
  if (const auto constant = optional<int64_t>(key + ".constant", "the raw value of every frame")) {
    rule.constant = static_cast<double>(*constant);
  }
  rule.unit = optional<std::string>(key + ".unit", "the unit of the board").value_or("");
  return rule;
}

void BoardParameters::read_heartbeat()
{
  BoardSettings & s = settings_;
  const std::string reply = required<std::string>("heartbeat.reply", "rx frame of the heartbeat");
  s.rules.timeout = required<double>("heartbeat.timeout", "s a right reply keeps the board alive");
  above_zero("heartbeat.timeout", s.rules.timeout);
  const std::string request =
    optional<std::string>("heartbeat.request", "tx frame that asks, empty: none").value_or("");
  s.reply = read_frame("rx", reply, optional<std::vector<std::string>>(
      "rx." + reply + ".fields", "fields of the reply").value_or(std::vector<std::string>()));
  s.rules.answers = !request.empty();
  if (!s.rules.answers) {
    return;
  }
  s.period = required<double>("heartbeat.period", "s between two requests");
  above_zero("heartbeat.period", s.period);
  s.value_max = required<int64_t>("heartbeat.value_max", "the numbers are 0 to this");
  in_range("heartbeat.value_max", s.value_max, 0, kMaxValue);
  s.request = read_frame("tx", request, {"first", "second"});
  codec::Data data{};
  const double top = static_cast<double>(s.value_max);
  for (const NamedField & number : s.request.fields) {
    if (!codec::encode(data, number.field, top)) {
      refuse("heartbeat.value_max", std::to_string(s.value_max) + " does not fit the two fields");
    }
  }
  bool has_sum = false;
  for (const NamedField & field : s.reply.fields) {
    if (field.name == "sum") {
      s.rules.sum_type = field.field.type;
      has_sum = true;
    }
  }
  if (!has_sum) {
    refuse("rx." + reply + ".fields", "a reply that holds the sum needs a field sum");
  }
}

FrameSpec BoardParameters::read_frame(
  const std::string & side, const std::string & name, const std::vector<std::string> & fields)
{
  const std::string prefix = side + "." + name;
  FrameSpec frame;
  frame.name = name;
  const int64_t type = required<int64_t>(prefix + ".type", "message type");
  in_range(prefix + ".type", type, 0, 255);
  frame.type = static_cast<uint8_t>(type);
  const int64_t length = required<int64_t>(prefix + ".length", "bytes");
  in_range(prefix + ".length", length, 0, kMaxLength);
  frame.length = static_cast<int>(length);
  for (const std::string & field : fields) {
    frame.fields.push_back(read_field(prefix, field));
    const codec::Field & found = frame.fields.back().field;
    if (found.offset + codec::size_of(found.type) > frame.length) {
      refuse(prefix + ".field." + field + ".offset", "the field is outside the frame");
    }
  }
  return frame;
}

NamedField BoardParameters::read_field(const std::string & prefix, const std::string & name)
{
  const std::string key = prefix + ".field." + name;
  NamedField found;
  found.name = name;
  const int64_t offset = required<int64_t>(key + ".offset", "first byte");
  in_range(key + ".offset", offset, 0, kMaxLength - 1);
  found.field.offset = static_cast<int>(offset);
  const std::string type = required<std::string>(key + ".type", "uint8, int16, ...");
  const auto kind = codec::type_from_name(type);
  if (!kind) {
    refuse(key + ".type", "unknown type " + type);
  }
  found.field.type = *kind;
  if (const auto mask = optional<int64_t>(key + ".mask", "bits of the raw value that count")) {
    if (*kind == codec::Type::kFloat32 || *mask < 1 ||
      *mask >= (int64_t{1} << (8 * codec::size_of(*kind))))
    {
      refuse(key + ".mask", "must be 1 and up and fit the type, and not a float32");
    }
    found.field.mask = static_cast<uint32_t>(*mask);
  }
  return found;
}

std::string BoardParameters::field_of(
  const std::string & parameter, const std::string & reference) const
{
  const std::string frame = settings_.reply.name + ".";
  if (reference.rfind(frame, 0) != 0 || reference.size() == frame.size()) {
    refuse(parameter, "'" + reference + "' is not <" + settings_.reply.name + ">.<field>");
  }
  const std::string name = reference.substr(frame.size());
  for (const NamedField & field : settings_.reply.fields) {
    if (field.name == name) {
      return name;
    }
  }
  refuse(parameter, "the reply has no field " + name);
}

void BoardParameters::read_status()
{
  HeartbeatRules & rules = settings_.rules;
  const auto field = optional<std::string>("status.field", "reply field of the status bits");
  if (!field || field->empty()) {
    return;
  }
  rules.status_field = field_of("status.field", *field);
  rules.status_names = required<std::vector<std::string>>(
    "status.names", "the name of bit 0, 1, ...");
}

void BoardParameters::read_ready()
{
  HeartbeatRules & rules = settings_.rules;
  const auto names = optional<std::vector<std::string>>(
    "ready.conditions", "conditions of readiness, in order");
  for (const std::string & name : names.value_or(std::vector<std::string>())) {
    const std::string key = "ready." + name;
    ReadyRule rule;
    rule.name = name;
    rule.reason = required<std::string>(key + ".reason", "why the board is not ready");
    const auto field = optional<std::string>(key + ".field", "reply field that has to be equal");
    if (field && !field->empty()) {
      rule.field = field_of(key + ".field", *field);
      const auto equals = optional<int64_t>(
        key + ".equals", "the value of the field, unset: the rule is not checked");
      if (!equals) {
        continue;  // a hash the launch could not compute: the board is not held back by it
      }
      rule.equals = *equals;
    } else {
      rule.status = required<std::string>(key + ".status", "status bit that has to be clear");
      rule.clear = optional<bool>(key + ".clear", "false: the bit has to be set").value_or(true);
      if (rules.status_field.empty()) {
        refuse(key + ".status", "needs status.field");
      }
    }
    rules.ready.push_back(rule);
  }
}

}  // namespace rover_can_boards
