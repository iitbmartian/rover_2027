// SnapshotTrigger: new problems in the rows, held back by the holdoff.
#include "rover_can_bus/can_supervisor/collectors/recorder/snapshot_trigger.hpp"

#include <algorithm>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/control/driver_keeper.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

using Problem = std::pair<std::string, std::string>;  // row name, reason

bool listed(const std::vector<Problem> & problems, const std::string & name)
{
  const auto same = [&name](const Problem & problem) {return problem.first == name;};
  return std::find_if(problems.begin(), problems.end(), same) != problems.end();
}

}  // namespace

SnapshotTrigger::SnapshotTrigger(const std::string & prefix, double holdoff)
: prefix_(prefix + ": "), holdoff_(holdoff), last_(-std::numeric_limits<double>::infinity())
{
}

std::optional<std::string> SnapshotTrigger::check(const std::vector<Row> & rows, double now)
{
  std::vector<Problem> problems;
  for (const Row & row : rows) {
    const std::string name = without_prefix(row.name, prefix_);
    const std::string why = name == "overall" ? "" : reason(name, row);
    if (!why.empty() && !listed(problems, name)) {
      problems.emplace_back(name, why);
    }
  }
  std::vector<Problem> fresh;
  for (const Problem & problem : problems) {
    if (known_.count(problem.first) == 0) {
      fresh.push_back(problem);
    }
  }
  known_.clear();
  for (const Problem & problem : problems) {
    known_.insert(problem.first);
  }
  std::vector<Problem> still;
  for (const Problem & waiting : pending_) {
    if (listed(problems, waiting.first)) {
      still.push_back(waiting);
    }
  }
  pending_ = still;
  for (const Problem & problem : fresh) {
    if (!listed(pending_, problem.first)) {
      pending_.push_back(problem);
    }
  }
  if (pending_.empty() || now - last_ < holdoff_) {
    return std::nullopt;
  }
  last_ = now;
  const std::string found = pending_.front().second;
  pending_.erase(pending_.begin());
  return found;
}

std::string SnapshotTrigger::reason(const std::string & name, const Row & row)
{
  const std::string first = before(before(row.message, ":"), ";");
  if (starts_with(name, "board") && row.level == Level::kError) {
    return name + " " + first;
  }
  if (starts_with(name, "bus") && driver_down(row)) {
    return name + " driver " + row.values.text("driver");
  }
  if (starts_with(name, "bus") && row.level == Level::kError) {
    return name + " " + first;
  }
  if (name == "system" && row.level == Level::kError) {
    return name + " " + first;
  }
  return "";
}

bool SnapshotTrigger::driver_down(const Row & row)
{
  // the driver is not active and its keeper is not bringing it up
  if (row.values.text("keeper") == kBringingUp) {
    return false;
  }
  return row.values.text("driver", "active") != "active";
}

}  // namespace rover_can_bus::supervisor
