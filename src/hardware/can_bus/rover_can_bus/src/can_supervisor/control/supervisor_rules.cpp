// CanSupervisor: one tracker and one keeper per bus, the planner and the summary.
#include "rover_can_bus/can_supervisor/control/supervisor_rules.hpp"

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace rover_can_bus::supervisor
{

namespace
{

CommandPlanner::BusBoards boards_of(const std::vector<BusWatch> & watches)
{
  CommandPlanner::BusBoards boards;
  for (const BusWatch & watch : watches) {
    boards.emplace_back(watch.bus, watch.boards);
  }
  return boards;
}

}  // namespace

CanSupervisor::CanSupervisor(
  const std::vector<BusWatch> & watches, SupervisorTimes times, KeeperOptions options,
  const std::string & prefix, double start)
: planner_(boards_of(watches)), summary_(prefix)
{
  for (const BusWatch & watch : watches) {
    order_.push_back(watch.bus);
    const BusTracker tracker(
      watch, times.manager_timeout, times.state_timeout, start, times.manager_expected);
    trackers_.emplace(watch.bus, tracker);
    keepers_.emplace(watch.bus, DriverKeeper(options));
  }
}

void CanSupervisor::set_times(const SupervisorTimes & times)
{
  for (auto & [bus, tracker] : trackers_) {
    tracker.set_timeouts(times.manager_timeout, times.state_timeout);
  }
}

void CanSupervisor::set_keeper_options(const KeeperOptions & options)
{
  for (auto & [bus, keeper] : keepers_) {
    keeper.set_options(options);
  }
}

void CanSupervisor::take_health(const std::string & bus, const HealthReading & reading, double now)
{
  trackers_.at(bus).take_health(reading, now);
}

void CanSupervisor::take_driver_state(
  const std::string & bus, const std::string & label, double now)
{
  trackers_.at(bus).take_driver_state(label, now);
}

std::vector<BusStep> CanSupervisor::steps(double now)
{
  std::vector<BusStep> found;
  bool may_start = true;
  for (const std::string & bus : order_) {
    const BusTracker & track = trackers_.at(bus);
    DriverKeeper & keeper = keepers_.at(bus);
    const std::string state = track.reading(now).driver_state;
    const auto step = keeper.decide(
      now, state, track.state_time(), track.confirmed(now), may_start);
    if (step) {
      found.emplace_back(bus, *step);
    }
    may_start = may_start && keeper.phase() != Phase::kStarting;
  }
  return found;
}

void CanSupervisor::step_done(const std::string & bus, Step step, bool ok, double now)
{
  keepers_.at(bus).done(step, ok, now);
}

CommandPlan CanSupervisor::plan(
  const std::string & action, const std::vector<std::string> & boards,
  const std::string & bus) const
{
  return planner_.plan(action, boards, bus);
}

void CanSupervisor::begin(const CommandPlan & plan)
{
  for (const std::string & bus : plan.whole) {
    DriverKeeper & keeper = keepers_.at(bus);
    keeper.hold(true);
    if (plan.action == "stop") {
      keeper.stop_on_purpose();
    }
  }
}

void CanSupervisor::finish(
  const CommandPlan & plan, const std::map<std::string, bool> & /*success_of*/)
{
  for (const std::string & bus : plan.whole) {
    DriverKeeper & keeper = keepers_.at(bus);
    keeper.hold(false);
    if (plan.action == "start" || plan.action == "restart") {
      keeper.start_wanted();
    }
  }
}

std::vector<Row> CanSupervisor::rows(
  double now, const std::map<std::string, std::vector<Report>> & bus_reports,
  const std::map<std::string, Report> & board_details, const std::optional<SystemReading> & system,
  const std::string & snapshot) const
{
  std::vector<BusReading> readings;
  for (const std::string & bus : order_) {
    const auto reports = bus_reports.find(bus);
    const std::vector<Report> none;
    const std::vector<Report> & given = reports != bus_reports.end() ? reports->second : none;
    const BusReading reading = trackers_.at(bus).reading(now, keepers_.at(bus).note(), given);
    readings.push_back(with_details(reading, board_details));
  }
  return summary_.rows(readings, system, snapshot);
}

BusReading CanSupervisor::with_details(
  BusReading reading, const std::map<std::string, Report> & details)
{
  if (!reading.health || details.empty()) {
    return reading;
  }
  for (BoardReading & board : reading.health->boards) {
    const auto found = details.find(board.name);
    if (found != details.end()) {
      board.extra_level = found->second.level;
      board.extra_text = found->second.text;
      board.extra_values = found->second.values;
    }
  }
  return reading;
}

}  // namespace rover_can_bus::supervisor
