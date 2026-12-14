#include "rover_can/config.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>

#include "rover_can/cpu_affinity.hpp"

namespace rover_can
{
namespace
{

constexpr int kIdBits = 11;
constexpr int64_t kMany = 1000000;
constexpr char kDevice[] = "{device}";

[[noreturn]] void fail(const std::string & parameter, const std::string & what)
{
  throw std::invalid_argument(parameter + ": " + what);
}

void in_range(const std::string & parameter, int64_t value, int64_t low, int64_t high)
{
  if (value < low || value > high) {
    fail(
      parameter, std::to_string(value) + " is not in " + std::to_string(low) + " to " +
      std::to_string(high));
  }
}

void positive(const std::string & parameter, double value)
{
  // the upper limit keeps the conversion to nanoseconds in range
  if (!std::isfinite(value) || value <= 0.0 || value > 1e6) {
    fail(parameter, std::to_string(value) + " is not above zero (and at most 1e6)");
  }
}

// A device name ends a topic name.
bool topic_token(const std::string & name)
{
  const auto letter = [](char c) {return c >= 'a' && c <= 'z';};
  return !name.empty() && letter(name.front()) && name.back() != '_' &&
         name.find("__") == std::string::npos &&
         std::all_of(
    name.begin(), name.end(),
    [&](char c) {return letter(c) || (c >= '0' && c <= '9') || c == '_';});
}

struct Message
{
  uint8_t type;
  TxRule rule;
  std::vector<int64_t> safe;
  bool at_start;
  std::vector<uint8_t> cancels;  // types
};

Message check_message(const std::string & key, const MessageSpec & spec, int64_t max_type)
{
  in_range(key + ".type", spec.type, 0, max_type);
  in_range(key + ".length", spec.length, 0, static_cast<int64_t>(kMaxData));

  Kind kind = Kind::kCommand;
  if (spec.kind == "event") {
    kind = Kind::kEvent;
  } else if (spec.kind == "stop") {
    kind = Kind::kStop;
  } else if (spec.kind != "command") {
    fail(key + ".kind", "'" + spec.kind + "' is not command, event or stop");
  }

  if (!spec.safe.empty()) {
    if (kind == Kind::kEvent) {
      fail(key + ".safe", "an event has no safe frame, only a command or a stop has");
    }
    if (static_cast<int64_t>(spec.safe.size()) != spec.length) {
      fail(
        key + ".safe", std::to_string(spec.safe.size()) + " bytes, but length is " +
        std::to_string(spec.length));
    }
    for (const int64_t byte : spec.safe) {
      in_range(key + ".safe", byte, 0, 255);
    }
  }
  return Message{
    static_cast<uint8_t>(spec.type), TxRule{kind, static_cast<uint8_t>(spec.length)}, spec.safe,
    spec.at_start, {}};
}

}  // namespace

void check_settings(const Settings & s)
{
  // an interface name has at most 15 characters
  if (s.channel.empty() || s.channel.size() > 15) {
    fail("channel", "'" + s.channel + "' is not an interface name");
  }
  in_range("bitrate", s.bitrate, 1, 1000000);
  in_range("restart_ms", s.restart_ms, 0, kMany);
  in_range("txqueuelen", s.txqueuelen, 1, kMany);
  in_range("irq_priority", s.irq_priority, 0, 99);
  // node_id and type are one byte each in CanFrame, and share the 11 bit id
  in_range("id_shift", s.id_shift, kIdBits - 8, 8);
  positive("command_timeout", s.command_timeout);
  positive("reconnect_period", s.reconnect_period);
  in_range("rx_priority", s.rx_priority, 0, 99);
  in_range("tx_priority", s.tx_priority, 0, 99);
  parse_cpu_list("rx_cpus", s.rx_cpus);
  parse_cpu_list("tx_cpus", s.tx_cpus);
  in_range("rx_buffer", s.rx_buffer, 1, 1 << 30);
  in_range("rx_batch", s.rx_batch, 1, kMany);
  in_range("rx_depth", s.rx_depth, 1, kMany);
  in_range("tx_depth", s.tx_depth, 1, kMany);
  for (const auto * pattern : {&s.rx_topic, &s.tx_topic}) {
    const std::string name = pattern == &s.rx_topic ? "rx_topic" : "tx_topic";
    const auto at = pattern->find(kDevice);
    if (at == std::string::npos || pattern->find(kDevice, at + 1) != std::string::npos) {
      fail(name, "'" + *pattern + "' must contain " + kDevice + " once");
    }
  }
  if (s.rx_topic == s.tx_topic) {
    fail("tx_topic", "is the same as rx_topic");
  }
  in_range("event_queue", s.event_queue, 1, kMany);
  positive("silent_after", s.silent_after);
  positive("diagnostics_rate", s.diagnostics_rate);
}

BusMap::BusMap(
  int64_t id_shift, const std::vector<ClassSpec> & classes,
  const std::vector<DeviceSpec> & devices)
{
  in_range("id_shift", id_shift, kIdBits - 8, 8);
  const int shift = static_cast<int>(id_shift);
  const int64_t max_type = (1 << shift) - 1;
  const int64_t max_node = (1 << (kIdBits - shift)) - 1;

  std::map<std::string, std::vector<Message>> by_class;
  for (const auto & board_class : classes) {
    if (by_class.count(board_class.name) != 0) {
      fail("classes", "'" + board_class.name + "' is listed twice");
    }
    auto & messages = by_class[board_class.name];
    std::set<uint8_t> types;
    for (const auto & spec : board_class.tx) {
      const std::string key = "class." + board_class.name + "." + spec.name;
      messages.push_back(check_message(key, spec, max_type));
      if (!types.insert(messages.back().type).second) {
        fail(key + ".type", std::to_string(spec.type) + " is used twice in this class");
      }
    }
    // a second pass: a message may name one listed after it
    for (std::size_t i = 0; i < messages.size(); ++i) {
      const auto & spec = board_class.tx[i];
      for (const auto & name : spec.cancels) {
        const auto other = std::find_if(
          board_class.tx.begin(), board_class.tx.end(),
          [&name](const MessageSpec & m) {return m.name == name;});
        if (other == board_class.tx.end()) {
          fail(
            "class." + board_class.name + "." + spec.name + ".cancels",
            "'" + name + "' is not a message of this class");
        }
        messages[i].cancels.push_back(static_cast<uint8_t>(other->type));
      }
    }
  }

  if (devices.empty()) {
    fail("devices", "empty, pass the parameter file configs/can/driver.yaml");
  }
  std::set<std::string> names;
  std::set<int64_t> ids;
  for (const auto & device : devices) {
    const std::string key = "device." + device.name;
    if (!topic_token(device.name)) {
      fail("devices", "'" + device.name + "' cannot be part of a topic name");
    }
    if (!names.insert(device.name).second) {
      fail("devices", "'" + device.name + "' is listed twice");
    }
    in_range(key + ".node_id", device.node_id, 0, max_node);
    in_range(key + ".tx_depth", device.tx_depth, 1, kMany);
    if (!ids.insert(device.node_id).second) {
      fail(key + ".node_id", std::to_string(device.node_id) + " is used by another device");
    }
    const auto messages = by_class.find(device.board_class);
    if (messages == by_class.end()) {
      fail(key + ".class", "'" + device.board_class + "' is not in classes");
    }

    const auto node = static_cast<uint8_t>(device.node_id);
    node_ids_.push_back(node);
    for (const auto & message : messages->second) {
      rules_.emplace(std::make_pair(node, message.type), message.rule);
      for (const uint8_t type : message.cancels) {
        cancels_[make_id(node, message.type, shift)].push_back(make_id(node, type, shift));
      }
      if (message.safe.empty()) {
        continue;
      }
      SafeRule rule;
      rule.safe.id = make_id(node, message.type, shift);
      rule.safe.length = message.rule.length;
      std::transform(
        message.safe.begin(), message.safe.end(), rule.safe.data.begin(),
        [](int64_t byte) {return static_cast<uint8_t>(byte);});
      rule.at_start = message.at_start;
      safe_rules_.push_back(rule);
    }
  }
}

std::string topic_of(const std::string & pattern, const std::string & device)
{
  std::string topic = pattern;
  const auto at = topic.find(kDevice);
  if (at != std::string::npos) {
    topic.replace(at, std::strlen(kDevice), device);
  }
  return topic;
}

const TxRule * BusMap::find(uint8_t node_id, uint8_t type) const
{
  const auto rule = rules_.find({node_id, type});
  return rule == rules_.end() ? nullptr : &rule->second;
}

}  // namespace rover_can
