#include "rover_can_bus/can_manager/live/manager_parameter_table.hpp"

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
using Row = std::pair<ParameterKind, ParameterCheck>;

std::map<std::string, Row> known()
{
  const ParameterKind live = ParameterKind::kLive;
  const ParameterKind restart = ParameterKind::kRestart;
  std::map<std::string, Row> table;
  for (const char * name :
    {"heartbeat_timeout", "silent_after", "publish_rate", "rate_period", "poll_period",
      "driver_timeout", "log_warn_period", "warn_period", "restart_delay"})
  {
    table[name] = {live, Checks::above_zero(name)};
  }
  // the limits of Controller and CsvLog
  table["control_timeout"] = {live, Checks::above_zero("control_timeout", 1e3)};
  table["reapply_period"] = {live, Checks::above_zero("reapply_period", 1e3)};
  table["restart_pause"] = {live, Checks::number_between("restart_pause", 0.0, 1e3)};
  table["good_before_healthy"] = {live, Checks::whole_number("good_before_healthy", 1, kMany)};
  table["log_max_bytes"] = {live, Checks::whole_number("log_max_bytes", 1024, int64_t{1} << 40)};
  table["log_files"] = {live, Checks::whole_number("log_files", 1, 1000)};

  table["channel"] = {restart, Checks::interface_name("channel")};
  table["id_shift"] = {restart, Checks::whole_number("id_shift", kIdBits - 8, 8)};
  table["bitrate"] = {restart, Checks::whole_number("bitrate", 1, 1000000)};
  table["stuff_factor"] = {restart, Checks::number_between("stuff_factor", 1.0, 2.0)};
  table["reconnect_period"] = {restart, Checks::above_zero("reconnect_period")};
  table["oldest_frame"] = {restart, Checks::above_zero("oldest_frame")};
  table["rx_buffer"] = {restart, Checks::whole_number("rx_buffer", 1, 1 << 30)};
  table["read_batch"] = {restart, Checks::whole_number("read_batch", 1, kMany)};
  table["batches_per_poll"] = {restart, Checks::whole_number("batches_per_poll", 1, kMany)};
  for (const char * name : {"health_depth", "diagnostics_depth", "listen_depth"}) {
    table[name] = {restart, Checks::whole_number(name, 1, kMany)};
  }
  for (const char * name :
    {"health_topic", "diagnostics_topic", "control_service", "reset_service",
      "get_state_service", "change_state_service", "set_boards_service", "driver_node"})
  {
    table[name] = {restart, Checks::text(name)};
  }
  return table;
}

}  // namespace

std::vector<ParameterEntry> ManagerParameterTable::build(const ManagerParameters & parameters)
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

}  // namespace rover_can_bus
