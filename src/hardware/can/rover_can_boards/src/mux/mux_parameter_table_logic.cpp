#include "rover_can_boards/mux/mux_parameter_table.hpp"

#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "rover_can_bus/parameters/parameter_checks.hpp"

namespace rover_can_boards
{
namespace
{

using rover_can_bus::ParameterEntry;
using rover_can_bus::ParameterKind;
using Checks = rover_can_bus::ParameterChecks;

constexpr int64_t kMaxDepth = 1000;

std::map<std::string, ParameterEntry> rows()
{
  std::map<std::string, ParameterEntry> found;
  const auto live = [&found](const std::string & name, double low, double high) {
      found[name] = {name, ParameterKind::kLive, Checks::number_between(name, low, high)};
    };
  live("bench_hold", 0.1, 10.0);
  live("check_period", 0.005, 1.0);
  live("restart_delay", 0.01, 60.0);
  found["board"] = {"board", ParameterKind::kRestart, Checks::text("board")};
  for (const char * name :
    {"controls_topic", "bench_topic", "command_topic", "safety_brake_topic", "source_topic"})
  {
    found[name] = {name, ParameterKind::kRestart, Checks::topic_name(name)};
  }
  found["command_depth"] = {
    "command_depth", ParameterKind::kRestart, Checks::whole_number("command_depth", 1, kMaxDepth)};
  return found;
}

}  // namespace

std::vector<ParameterEntry> MuxParameterTable::build(const std::vector<std::string> & names)
{
  const auto known = rows();
  std::vector<ParameterEntry> entries;
  for (const std::string & name : names) {
    const auto row = known.find(name);
    if (row == known.end()) {
      throw std::invalid_argument(name + ": has no row in the parameter table of the mux");
    }
    entries.push_back(row->second);
  }
  return entries;
}

}  // namespace rover_can_boards
