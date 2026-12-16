#include "rover_can_bus/can_bus/live/bus_parameter_table.hpp"

#include <climits>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/board_rules/value_checks.hpp"
#include "rover_can_bus/parameters/parameter_checks.hpp"

namespace rover_can_bus
{
namespace
{

using Checks = ParameterChecks;

// name -> check, for the live values and the restart values that have a rule of their own
std::map<std::string, std::pair<ParameterKind, ParameterCheck>> known()
{
  const ParameterKind live = ParameterKind::kLive;
  const ParameterKind restart = ParameterKind::kRestart;
  std::map<std::string, std::pair<ParameterKind, ParameterCheck>> table;
  for (const char * name :
    {"command_timeout", "reconnect_period", "silent_after", "retry_pause", "retry_for",
      "report_every", "safe_retry_every", "receive_wait", "link_wait", "send_tick_min",
      "send_tick_max", "heartbeat_tick", "warn_period", "diagnostics_rate", "restart_delay",
      "stats_rate"})
  {
    table[name] = {live, Checks::above_zero(name)};
  }
  table["rx_timing"] = {live, Checks::flag("rx_timing")};
  table["trace.direction"] = {live, Checks::one_of("trace.direction", {"rx", "tx", "both"})};
  table["trace.throttle"] = {live, Checks::number_between("trace.throttle", 0.0, 1e6)};

  table["channel"] = {restart, Checks::interface_name("channel")};
  table["bitrate"] = {restart, Checks::whole_number("bitrate", 1, 1000000)};
  table["restart_ms"] = {restart, Checks::whole_number("restart_ms", 0, kMany)};
  table["txqueuelen"] = {restart, Checks::whole_number("txqueuelen", 1, kMany)};
  table["irq_priority"] = {restart, Checks::whole_number("irq_priority", 0, 99)};
  table["id_shift"] = {restart, Checks::whole_number("id_shift", kIdBits - 8, 8)};
  table["rx_priority"] = {restart, Checks::whole_number("rx_priority", 0, 99)};
  table["tx_priority"] = {restart, Checks::whole_number("tx_priority", 0, 99)};
  table["rx_cpus"] = {restart, Checks::cpu_list("rx_cpus")};
  table["tx_cpus"] = {restart, Checks::cpu_list("tx_cpus")};
  table["rx_buffer"] = {restart, Checks::whole_number("rx_buffer", 1, 1 << 30)};
  table["rx_batch"] = {restart, Checks::whole_number("rx_batch", 1, kMany)};
  table["rx_depth"] = {restart, Checks::whole_number("rx_depth", 1, kMany)};
  table["tx_depth"] = {restart, Checks::whole_number("tx_depth", 1, kMany)};
  table["event_queue"] = {restart, Checks::whole_number("event_queue", 1, kMany)};
  table["diagnostics_depth"] = {restart, Checks::whole_number("diagnostics_depth", 1, kMany)};
  table["stats_depth"] = {restart, Checks::whole_number("stats_depth", 1, kMany)};
  table["event_log_size"] = {restart, Checks::whole_number("event_log_size", 1, kMany)};
  table["rx_topic"] = {restart, Checks::device_pattern("rx_topic")};
  table["tx_topic"] = {restart, Checks::device_pattern("tx_topic")};
  table["set_boards_service"] = {restart, Checks::text("set_boards_service")};
  table["diagnostics_topic"] = {restart, Checks::text("diagnostics_topic")};
  table["bus_stats_topic"] = {restart, Checks::text("bus_stats_topic")};
  table["dump_service"] = {restart, Checks::text("dump_service")};
  return table;
}

bool ends_with(const std::string & text, const std::string & end)
{
  return text.size() >= end.size() && text.compare(text.size() - end.size(), end.size(), end) == 0;
}

}  // namespace

std::vector<ParameterEntry> BusParameterTable::build(const BusParameters & parameters)
{
  auto table = known();
  std::vector<std::string> boards;
  for (const DeviceSpec & device : parameters.devices()) {
    boards.push_back(device.name);
  }
  table["trace.boards"] = {ParameterKind::kLive, Checks::names_in("trace.boards", boards)};
  std::vector<ParameterEntry> entries;
  for (const std::string & name : parameters.names()) {
    ParameterEntry entry;
    entry.name = name;
    const auto found = table.find(name);
    if (found != table.end()) {
      entry.kind = found->second.first;
      entry.check = found->second.second;
    } else if (ends_with(name, ".tx_depth") && name.rfind("device.", 0) == 0) {
      entry.check = Checks::whole_number(name, 1, kMany);
    } else {
      entry.check = Checks::any();
    }
    entries.push_back(entry);
  }
  for (const auto & beat : parameters.heartbeat_classes()) {
    const std::string key = "class." + beat.first + ".heartbeat.";
    for (ParameterEntry & entry : entries) {
      if (entry.name == key + "period") {
        entry.kind = ParameterKind::kLive;
        entry.check = Checks::above_zero(entry.name);
      } else if (entry.name == key + "value_max") {
        entry.kind = ParameterKind::kLive;
        const BusParameters * source = &parameters;
        const std::string class_name = beat.first;
        const ParameterCheck whole = Checks::whole_number(entry.name, 0, INT32_MAX);
        entry.check = [source, class_name, whole](const rclcpp::ParameterValue & value) {
            const std::string why = whole(value);
            return why.empty() ? source->heartbeat_fit(class_name, value.get<int64_t>()) : why;
          };
      }
    }
  }
  return entries;
}

}  // namespace rover_can_bus
