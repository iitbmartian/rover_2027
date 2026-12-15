#include "rover_can_bus/can_supervisor/live/supervisor_parameter_table.hpp"

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/parameters/parameter_checks.hpp"

namespace rover_can_bus::supervisor
{
namespace
{

using Checks = ParameterChecks;
using Row = std::pair<ParameterKind, ParameterCheck>;

std::map<std::string, Row> known()
{
  const ParameterKind live = ParameterKind::kLive;
  const ParameterKind restart = ParameterKind::kRestart;
  std::map<std::string, Row> table;
  for (const char * name :
    {"period", "status_rate", "manager_timeout", "state_timeout", "collect_period",
      "command_limit", "rate_window", "beat_timeout", "restart_delay"})
  {
    table[name] = {live, Checks::above_zero(name)};
  }
  for (const char * name :
    {"confirm_timeout", "command_timeout", "recover_after", "flat_after", "log_window",
      "temperature_warn", "latency_warn", "restart_window", "snapshot_window", "snapshot_holdoff",
      "snapshot_notice", "doctor_wait", "control_wait", "control_answer"})
  {
    table[name] = {live, Checks::number_between(name, 0.0, 1e9)};
  }
  table["rate_fraction"] = {live, Checks::number_between("rate_fraction", 0.0, 1.0)};
  table["max_retries"] = {live, Checks::whole_number("max_retries", 0, 1000000)};
  table["log_lines"] = {live, Checks::whole_number("log_lines", 0, 100000)};
  table["snapshot_frames"] = {live, Checks::whole_number("snapshot_frames", 1, 10000000)};
  table["snapshot_files"] = {live, Checks::whole_number("snapshot_files", 1, 100000)};
  for (const char * name :
    {"recover", "interface_check", "controller_check", "power_check", "kernel_log"})
  {
    table[name] = {live, Checks::flag(name)};
  }
  table["setup_command"] = {live, Checks::any()};

  for (const char * name : {"board_details", "recorder", "manager_expected"}) {
    table[name] = {restart, Checks::flag(name)};
  }
  for (const char * name : {"ask_limit", "change_limit", "manager_wait"}) {
    table[name] = {restart, Checks::above_zero(name)};
  }
  table["frame_depth"] = {restart, Checks::whole_number("frame_depth", 1, 1000000)};
  table["irq_priority"] = {restart, Checks::whole_number("irq_priority", 0, 99)};
  for (const char * name :
    {"status_topic", "control_service", "snapshot_service", "log_dir"})
  {
    table[name] = {restart, Checks::text(name)};
  }
  table["rx_topic"] = {restart, Checks::device_pattern("rx_topic")};
  table["tx_topic"] = {restart, Checks::device_pattern("tx_topic")};
  table["health_topic"] = {restart, Checks::device_pattern("health_topic")};
  return table;
}

}  // namespace

std::vector<ParameterEntry> SupervisorParameterTable::build(const SupervisorParameters & parameters)
{
  const auto table = known();
  std::vector<ParameterEntry> entries;
  for (const std::string & name : parameters.names()) {
    ParameterEntry entry;
    entry.name = name;
    const auto found = table.find(name);
    if (found != table.end()) {
      entry.kind = found->second.first;
      entry.check = found->second.second;
    } else {
      entry.check = Checks::any();
    }
    entries.push_back(entry);
  }
  return entries;
}

}  // namespace rover_can_bus::supervisor
