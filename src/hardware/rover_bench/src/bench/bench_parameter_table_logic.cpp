#include "rover_bench/bench/bench_parameter_table.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/parameters/parameter_checks.hpp"

namespace rover_bench
{
namespace
{

using rover_can_bus::ParameterCheck;
using rover_can_bus::ParameterEntry;
using rover_can_bus::ParameterKind;
using Checks = rover_can_bus::ParameterChecks;

constexpr double kMaxSeconds = 3600.0;  // the longest period of the ODrive start numbers
constexpr int64_t kMaxCount = 1000;

ParameterEntry live(const std::string & name, ParameterCheck check)
{
  return {name, ParameterKind::kLive, std::move(check)};
}

ParameterEntry restart(const std::string & name, ParameterCheck check)
{
  return {name, ParameterKind::kRestart, std::move(check)};
}

std::map<std::string, ParameterEntry> named_rows()
{
  std::map<std::string, ParameterEntry> rows;
  const auto add = [&rows](ParameterEntry entry) {rows[entry.name] = std::move(entry);};
  add(live("tick_period", Checks::number_between("tick_period", 0.005, 0.05)));
  add(live("mux_hold", Checks::number_between("mux_hold", 0.1, 10.0)));
  add(live("restart_delay", Checks::number_between("restart_delay", 0.01, 60.0)));
  add(live("zero_frames", Checks::whole_number("zero_frames", 1, kMaxCount)));
  for (const char * name :
    {"odrive.closed_loop_state", "odrive.velocity_mode", "odrive.passthrough_input"})
  {
    add(live(name, Checks::whole_number(name, 0, kMaxCount)));
  }
  for (const char * name :
    {"odrive.mode_resend_period", "odrive.start_retry_period", "odrive.status_timeout"})
  {
    add(live(name, Checks::above_zero(name, kMaxSeconds)));
  }
  for (const char * name : {"run_action", "stop_all_service", "safety_brake_topic"}) {
    add(restart(name, Checks::topic_name(name)));
  }
  add(restart("command_depth", Checks::whole_number("command_depth", 1, kMaxCount)));
  add(restart("boards", Checks::any()));
  return rows;
}

// The row of <board>.<key>; empty when the key is none of them.
std::optional<ParameterEntry> board_row(const std::string & name)
{
  const auto dot = name.rfind('.');
  if (dot == std::string::npos) {
    return std::nullopt;
  }
  const std::string key = name.substr(dot + 1);
  if (key == "message") {
    return restart(name, Checks::one_of(name, {"stm32", "stm32_servo", "odrive"}));
  }
  if (key == "boxes") {
    return restart(
      name, Checks::names_in(name, {"motor1", "motor2", "servo", "input_velocity"}));
  }
  if (key == "mux_node") {
    return restart(name, Checks::any());
  }
  if (key == "command_topic" || key == "source_topic" || key == "state_topic") {
    return restart(name, Checks::topic_name(name));
  }
  return std::nullopt;
}

}  // namespace

std::vector<ParameterEntry> BenchParameterTable::build(
  const std::vector<std::string> & names)
{
  const auto known = named_rows();
  std::vector<ParameterEntry> entries;
  for (const std::string & name : names) {
    const auto row = known.find(name);
    if (row != known.end()) {
      entries.push_back(row->second);
      continue;
    }
    const auto of_board = board_row(name);
    if (!of_board) {
      throw std::invalid_argument(name + ": has no row in the parameter table of the Bench");
    }
    entries.push_back(*of_board);
  }
  return entries;
}

}  // namespace rover_bench
