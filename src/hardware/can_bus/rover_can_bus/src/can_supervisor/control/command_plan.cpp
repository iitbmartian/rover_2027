// CommandPlanner: the managers a request goes to, or why it is refused.
#include "rover_can_bus/can_supervisor/control/command_plan.hpp"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

bool has(const std::vector<std::string> & names, const std::string & name)
{
  return std::find(names.begin(), names.end(), name) != names.end();
}

}  // namespace

CommandPlanner::CommandPlanner(BusBoards boards)
: boards_(std::move(boards))
{
}

CommandPlan CommandPlanner::plan(
  const std::string & action, const std::vector<std::string> & boards,
  const std::string & bus) const
{
  const std::string error = refusal(action, boards, bus);
  if (!error.empty()) {
    return {action, {}, {}, error};
  }
  CommandPlan found{action, {}, {}, ""};
  for (const auto & [name, names] : boards_) {
    if (!boards.empty()) {
      Forward forward{name, {}};
      for (const std::string & board : names) {
        if (has(boards, board)) {
          forward.boards.push_back(board);
        }
      }
      if (!forward.boards.empty()) {
        found.forwards.push_back(forward);
      }
    } else if (bus.empty() || name == bus) {
      found.forwards.push_back(Forward{name, {}});
      found.whole.push_back(name);
    }
  }
  return found;
}

std::string CommandPlanner::refusal(
  const std::string & action, const std::vector<std::string> & boards,
  const std::string & bus) const
{
  std::vector<std::string> every;
  std::vector<std::string> buses;
  for (const auto & [name, names] : boards_) {
    buses.push_back(name);
    every.insert(every.end(), names.begin(), names.end());
  }
  if (!has({"start", "stop", "restart", "status"}, action)) {
    return "action must be start, stop, restart or status, got " + action;
  }
  if (!bus.empty() && !has_bus(bus)) {
    return "unknown bus " + bus + ", buses are " + join(buses, ", ");
  }
  for (const std::string & board : boards) {
    if (!has(every, board)) {
      return "unknown board " + board + ", boards are " + join(every, ", ");
    }
    for (const auto & [home, names] : boards_) {
      if (has(names, board)) {
        if (!bus.empty() && home != bus) {
          return "board " + board + " is on " + home + ", not on " + bus;
        }
        break;
      }
    }
  }
  return "";
}

bool CommandPlanner::has_bus(const std::string & bus) const
{
  for (const auto & entry : boards_) {
    if (entry.first == bus) {
      return true;
    }
  }
  return false;
}

Answer combine(const std::vector<BusAnswer> & results)
{
  if (results.empty()) {
    return {false, "no bus to ask"};
  }
  bool success = true;
  std::vector<std::string> lines;
  for (const BusAnswer & result : results) {
    success = success && result.success;
    lines.push_back(result.bus + ": " + trimmed(result.text));
  }
  return {success, join(lines, "\n")};
}

}  // namespace rover_can_bus::supervisor
