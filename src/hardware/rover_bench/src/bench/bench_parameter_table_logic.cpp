#include "rover_bench/bench/bench_parameter_table.hpp"

#include <cmath>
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
using Current = BenchParameterTable::Current;

constexpr double kMaxSeconds = 3600.0;  // the longest run a limit may allow
constexpr double kMaxValue = 1e6;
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

// `check`, and then that the two numbers of a box fit: |default| <= max. `other` is the one of the
// two that stays.
ParameterCheck fits(
  ParameterCheck check, const std::string & other, bool other_is_max, const Current & current)
{
  return [check, other, other_is_max, current](const rclcpp::ParameterValue & value) {
           const std::string why = check(value);
           const std::optional<double> kept = why.empty() ? current(other) : std::nullopt;
           if (!kept) {
             return why;
           }
           const double max = other_is_max ? *kept : value.get<double>();
           const double start = other_is_max ? value.get<double>() : *kept;
           if (std::abs(start) <= max) {
             return std::string();
           }
           return other + " is " + std::to_string(*kept) + ": change it first, the default of a " +
                  "box may not be beyond its max";
         };
}

// The row of <board>.<key> or <board>.<box>.<key>; empty when the key is none of them.
std::optional<ParameterEntry> board_row(const std::string & name, const Current & current)
{
  const auto dot = name.rfind('.');
  if (dot == std::string::npos) {
    return std::nullopt;
  }
  const std::string at = name.substr(0, dot + 1);
  const std::string key = name.substr(dot + 1);
  const bool of_box = at.find('.') != dot;
  if (of_box) {
    if (key == "max") {
      return live(name, fits(Checks::above_zero(name, kMaxValue), at + "default", false, current));
    }
    if (key == "default") {
      return live(
        name, fits(
          Checks::number_between(name, -kMaxValue, kMaxValue), at + "max", true, current));
    }
    if (key == "max_seconds") {
      return live(name, Checks::above_zero(name, kMaxSeconds));
    }
    return key == "unit" ? std::optional(live(name, Checks::text(name))) : std::nullopt;
  }
  if (key == "seconds") {
    return live(name, Checks::above_zero(name, kMaxSeconds));
  }
  if (key == "message") {
    return restart(name, Checks::one_of(name, {"stm32", "odrive"}));
  }
  if (key == "boxes") {
    return restart(name, Checks::names_in(name, {"motor1", "motor2", "input_velocity"}));
  }
  if (key == "command_topic" || key == "source_topic" || key == "state_topic") {
    return restart(name, Checks::topic_name(name));
  }
  return std::nullopt;
}

}  // namespace

std::vector<ParameterEntry> BenchParameterTable::build(
  const std::vector<std::string> & names, const Current & current)
{
  const auto known = named_rows();
  std::vector<ParameterEntry> entries;
  for (const std::string & name : names) {
    const auto row = known.find(name);
    if (row != known.end()) {
      entries.push_back(row->second);
      continue;
    }
    const auto of_board = board_row(name, current);
    if (!of_board) {
      throw std::invalid_argument(name + ": has no row in the parameter table of the Bench");
    }
    entries.push_back(*of_board);
  }
  return entries;
}

}  // namespace rover_bench
