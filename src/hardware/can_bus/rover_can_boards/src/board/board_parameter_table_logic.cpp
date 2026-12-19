#include "rover_can_boards/board/board_parameter_table.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/codec/codec.hpp"
#include "rover_can_bus/parameters/parameter_checks.hpp"

namespace rover_can_boards
{
namespace
{

using rover_can_bus::ParameterCheck;
using rover_can_bus::ParameterEntry;
using rover_can_bus::ParameterKind;
using Checks = rover_can_bus::ParameterChecks;
using Row = std::pair<ParameterKind, ParameterCheck>;

constexpr int64_t kMaxInt = 2147483647;
constexpr int64_t kMaxLength = 8;

Row live(ParameterCheck check)
{
  return {ParameterKind::kLive, std::move(check)};
}

Row restart(ParameterCheck check)
{
  return {ParameterKind::kRestart, std::move(check)};
}

// A relative or absolute topic or service name: letters, digits, _ and / and ~, no empty part.
ParameterCheck topic_name(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
             return name + ": is not text";
           }
           const std::string & text = value.get<std::string>();
           const bool bad_char = std::any_of(
             text.begin(), text.end(), [](unsigned char c) {
               return !(std::isalnum(c) || c == '_' || c == '/' || c == '~');
             });
           if (text.empty() || bad_char || text.find("//") != std::string::npos ||
             text.back() == '/' || std::isdigit(static_cast<unsigned char>(text.front())))
           {
             return name + ": '" + text + "' is not a topic or service name";
           }
           return "";
         };
}

ParameterCheck number_type(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
             !rover_can_bus::codec::type_from_name(value.get<std::string>()))
           {
             return name + ": is not a number type (uint8, int16, ...)";
           }
           return "";
         };
}

// A number other than 0, not NaN or infinite.
ParameterCheck nonzero(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
             return name + ": is not a number";
           }
           const double number = value.get<double>();
           if (!std::isfinite(number) || number == 0.0) {
             return name + ": " + std::to_string(number) + " is not a number other than 0";
           }
           return "";
         };
}

// [first, last] of a counter: two whole numbers, 0 or more, first not above last.
ParameterCheck counter_pair(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
             return name + ": is not a list of whole numbers";
           }
           const auto & pair = value.get<std::vector<int64_t>>();
           if (pair.size() != 2 || pair[0] < 0 || pair[0] > pair[1]) {
             return name + ": must be [first, last] with first from 0 and not above last";
           }
           return "";
         };
}

// The bytes of a safe frame: whole numbers from 0 to 255.
ParameterCheck bytes(const std::string & name)
{
  return [name](const rclcpp::ParameterValue & value) -> std::string {
           if (value.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
             return name + ": is not a list of whole numbers";
           }
           for (const int64_t byte : value.get<std::vector<int64_t>>()) {
             if (byte < 0 || byte > 255) {
               return name + ": " + std::to_string(byte) + " is not a byte from 0 to 255";
             }
           }
           return "";
         };
}

std::map<std::string, Row> named_rows()
{
  std::map<std::string, Row> rows;
  for (const char * name :
    {"diagnostics_rate", "health_period", "heartbeat.period", "heartbeat.timeout",
      "restart_delay"})
  {
    rows[name] = live(Checks::above_zero(name));
  }
  rows["trace.direction"] = live(Checks::one_of("trace.direction", {"rx", "tx", "both", "none"}));
  rows["trace.throttle"] = live(Checks::number_between("trace.throttle", 0.0, 1e6));
  rows["event_log_size"] = live(Checks::whole_number("event_log_size", 1, 1000000));

  rows["board"] = restart(Checks::text("board"));
  rows["node_id"] = restart(Checks::whole_number("node_id", 0, 255));
  for (const char * name :
    {"rx_topic", "tx_topic", "health_topic", "diagnostics_topic", "state_topic", "command_topic",
      "bench_command_topic", "bench_release_topic", "brake_topic", "dump_service"})
  {
    rows[name] = restart(topic_name(name));
  }
  rows["heartbeat.reply"] = restart(Checks::text("heartbeat.reply"));
  for (const char * name : {"rx_depth", "tx_depth", "state_depth", "command_depth"}) {
    rows[name] = restart(Checks::whole_number(name, 1, kMaxInt));
  }
  rows["accept_commands"] = restart(Checks::flag("accept_commands"));
  rows["heartbeat.value_max"] = restart(Checks::whole_number("heartbeat.value_max", 0, kMaxInt));
  for (const char * name :
    {"heartbeat.request", "status.field", "status.names", "ready.conditions", "rx_frames",
      "tx_frames"})
  {
    rows[name] = restart(Checks::any());
  }
  return rows;
}

// The row of a frame rule (rx.<frame>.<key>), a field rule (rx.<frame>.field.<field>.<key>) or a
// ready rule (ready.<name>.<key>); empty when the key is none of them.
std::optional<Row> rule_row(const std::string & name)
{
  const std::string key = name.substr(name.rfind('.') + 1);
  const bool is_rule = name.rfind("rx.", 0) == 0 || name.rfind("tx.", 0) == 0;
  if (name.rfind("ready.", 0) == 0) {
    if (key == "field" || key == "status") {
      return restart(Checks::any());
    }
    if (key == "equals") {
      return restart(Checks::whole_number(name, std::numeric_limits<int64_t>::min(),
        std::numeric_limits<int64_t>::max()));
    }
    if (key == "clear") {
      return restart(Checks::flag(name));
    }
    if (key == "reason") {
      return restart(Checks::text(name));
    }
    return std::nullopt;
  }
  if (!is_rule) {
    return std::nullopt;
  }
  if (name.find(".field.") != std::string::npos) {
    if (key == "offset") {
      return restart(Checks::whole_number(name, 0, kMaxLength - 1));
    }
    if (key == "type") {
      return restart(number_type(name));
    }
    if (key == "scale") {
      return restart(nonzero(name));
    }
    if (key == "full") {
      return restart(Checks::above_zero(name, 1e18));
    }
    if (key == "invalid" || key == "constant") {
      return restart(Checks::whole_number(name, std::numeric_limits<int64_t>::min(),
        std::numeric_limits<int64_t>::max()));
    }
    if (key == "mask") {
      return restart(Checks::whole_number(name, 1, 0xFFFFFFFFLL));
    }
    if (key == "range") {
      return restart(Checks::whole_number(name, 1, kMaxInt * 4));
    }
    if (key == "sign_offset") {
      return restart(Checks::whole_number(name, 0, kMaxLength - 1));
    }
    if (key == "counter") {
      return restart(counter_pair(name));
    }
    if (key == "unit") {
      return restart(Checks::any());
    }
    return std::nullopt;
  }
  if (key == "type") {
    return restart(Checks::whole_number(name, 0, 255));
  }
  if (key == "length") {
    return restart(Checks::whole_number(name, 0, kMaxLength));
  }
  if (key == "at_start") {
    return restart(Checks::flag(name));
  }
  if (key == "safe") {
    return restart(bytes(name));
  }
  if (key == "fields" || key == "send_when" || key == "unless" || key == "cancels") {
    return restart(Checks::any());
  }
  return std::nullopt;
}

}  // namespace

std::vector<ParameterEntry> BoardParameterTable::build(const std::vector<std::string> & names)
{
  const std::map<std::string, Row> rows = named_rows();
  std::vector<ParameterEntry> entries;
  std::set<std::string> seen;
  for (const std::string & name : names) {
    if (!seen.insert(name).second) {
      continue;
    }
    ParameterEntry entry;
    entry.name = name;
    const auto found = rows.find(name);
    if (found != rows.end()) {
      entry.kind = found->second.first;
      entry.check = found->second.second;
    } else {
      const auto rule = rule_row(name);
      if (!rule) {
        throw std::invalid_argument(name + ": is no row of the board parameter table");
      }
      entry.kind = rule->first;
      entry.check = rule->second;
    }
    entries.push_back(entry);
  }
  return entries;
}

}  // namespace rover_can_boards
