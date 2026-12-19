// CanSupervisor: the supervisor's rules as one object: trackers, keepers, the planner and the
// summary, with no ROS.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_can_bus/can_supervisor/control/command_plan.hpp"
#include "rover_can_bus/can_supervisor/control/driver_keeper.hpp"
#include "rover_can_bus/can_supervisor/links/bus_watch.hpp"
#include "rover_can_bus/can_supervisor/status/bus_tracker.hpp"
#include "rover_can_bus/can_supervisor/status/can_summary.hpp"

namespace rover_can_bus::supervisor
{

/// The timeouts of the trackers, and whether a manager is launched.
struct SupervisorTimes
{
  double manager_timeout = 0.0;  ///< s without a CanHealth: the manager is silent
  double state_timeout = 0.0;    ///< s without a GetState answer: the driver does not answer
  bool manager_expected = true;  ///< false: no manager runs, so none is waited for
};

/// A lifecycle step for the driver of one bus.
using BusStep = std::pair<std::string, Step>;

/// What the supervisor knows and decides: feed it what arrives, ask it what to do.
/**
 * Times are seconds of any steady clock, passed in. A bus named in a call must be one of the
 * watches; another throws std::out_of_range.
 *
 * \code{.cpp}
 * rover_can_bus::supervisor::BusWatch can0;
 * can0.bus = "can0";
 * can0.boards = {"fr"};
 * rover_can_bus::supervisor::CanSupervisor supervisor(
 *   {can0}, {3.0, 2.0, true}, {true, 2.0, 5, 10.0}, "can_supervisor", 0.0);
 * supervisor.take_driver_state("can0", "unconfigured", 1.0);
 * const auto steps = supervisor.steps(1.0);
 * EXPECT_EQ(steps.front().second, rover_can_bus::supervisor::Step::kConfigure);
 * \endcode
 */
class CanSupervisor
{
public:
  /// `prefix` begins every row name; `start` is when watching began.
  CanSupervisor(
    const std::vector<BusWatch> & watches, SupervisorTimes times, KeeperOptions options,
    const std::string & prefix, double start);

  /// New timeouts of the trackers; the state of every bus stays.
  void set_times(const SupervisorTimes & times);

  /// New settings of the keepers; the tries counted so far stay.
  void set_keeper_options(const KeeperOptions & options);

  /// A HealthReading of the manager of `bus` arrived.
  void take_health(const std::string & bus, const HealthReading & reading, double now);

  /// The driver of `bus` answered GetState.
  void take_driver_state(const std::string & bus, const std::string & label, double now);

  /// The lifecycle steps to take now, at most one per bus, buses in order. A bus comes up only
  /// after the buses before it are settled (up, stopped or given up).
  std::vector<BusStep> steps(double now);

  /// The step reported by steps() ended.
  void step_done(const std::string & bus, Step step, bool ok, double now);

  /// The CommandPlan of a control request.
  CommandPlan plan(
    const std::string & action, const std::vector<std::string> & boards,
    const std::string & bus) const;

  /// A planned command starts: hold the drivers it addresses, note a stop on purpose.
  void begin(const CommandPlan & plan);

  /// The command ended; `success_of` holds each bus's result. A failed start is left to the
  /// keeper.
  void finish(const CommandPlan & plan, const std::map<std::string, bool> & success_of);

  /// The status rows. `bus_reports` are the collectors' reports by bus, `board_details` the board
  /// collector's report by board, `system` none without the power collector.
  std::vector<Row> rows(
    double now, const std::map<std::string, std::vector<Report>> & bus_reports,
    const std::map<std::string, Report> & board_details,
    const std::optional<SystemReading> & system,
    const std::string & snapshot) const;

private:
  static BusReading with_details(BusReading reading, const std::map<std::string, Report> & details);

  std::vector<std::string> order_;
  std::map<std::string, BusTracker> trackers_;
  std::map<std::string, DriverKeeper> keepers_;
  CommandPlanner planner_;
  CanSummary summary_;
};

}  // namespace rover_can_bus::supervisor
