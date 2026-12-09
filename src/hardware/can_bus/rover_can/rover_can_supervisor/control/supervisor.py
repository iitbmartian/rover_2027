"""The supervisor's rules as one object: trackers, keepers, the planner and the summary."""

from dataclasses import dataclass, replace

from rover_can_supervisor.control.command_plan import CommandPlanner
from rover_can_supervisor.control.driver_keeper import DriverKeeper
from rover_can_supervisor.status.bus_tracker import BusTracker
from rover_can_supervisor.status.can_summary import CanSummary


@dataclass(frozen=True)
class SupervisorTimes:
    """The timeouts of the trackers, and whether a manager is launched.

    Example:
        >>> SupervisorTimes(3.0, 2.0, manager_expected=True).state_timeout
        2.0
    """

    manager_timeout: float  # s without a CanHealth: the manager is silent
    state_timeout: float  # s without a GetState answer: the driver does not answer
    manager_expected: bool  # false: no manager runs, so none is waited for


class CanSupervisor:
    """What the supervisor knows and decides, with no ROS: feed it what arrives, ask what to do.

    Example:
        >>> supervisor = CanSupervisor(
        ...     watches, times, options, "can_supervisor", start=0.0)  # doctest: +SKIP
        >>> supervisor.take_driver_state("drive", "unconfigured", 1.0)  # doctest: +SKIP
        >>> supervisor.steps(1.0)  # doctest: +SKIP
        [('drive', 'configure')]
    """

    def __init__(self, watches, times, options, prefix, start):
        self._order = [w.bus for w in watches]
        self._trackers = {
            w.bus: BusTracker(
                w, times.manager_timeout, times.state_timeout, start, times.manager_expected
            )
            for w in watches
        }
        self._keepers = {w.bus: DriverKeeper(options) for w in watches}
        self._planner = CommandPlanner({w.bus: w.boards for w in watches})
        self._summary = CanSummary(prefix)

    def take_health(self, bus, reading, now):
        """A HealthReading of the manager of `bus` arrived."""
        self._trackers[bus].take_health(reading, now)

    def take_driver_state(self, bus, label, now):
        """The driver of `bus` answered GetState."""
        self._trackers[bus].take_driver_state(label, now)

    def steps(self, now):
        """The lifecycle steps to take now, [(bus, step)], at most one per bus, buses in order.

        A bus comes up only after the buses before it are settled (up, stopped or given up).
        """
        found, may_start = [], True
        for bus in self._order:
            track, keeper = self._trackers[bus], self._keepers[bus]
            reading = track.reading(now)
            step = keeper.decide(
                now, reading.driver_state, track.state_time, track.confirmed(now), may_start
            )
            if step:
                found.append((bus, step))
            may_start = may_start and keeper.phase != "starting"
        return found

    def step_done(self, bus, step, ok, now):
        """The step reported by steps ended."""
        self._keepers[bus].done(step, ok, now)

    def plan(self, action, boards, bus):
        """The CommandPlan of a control request."""
        return self._planner.plan(action, boards, bus)

    def begin(self, plan):
        """A planned command starts: hold the drivers it addresses, note a stop on purpose."""
        for bus in plan.whole:
            keeper = self._keepers[bus]
            keeper.hold(True)
            if plan.action == "stop":
                keeper.stop_on_purpose()

    def finish(self, plan, success_of):
        """The command ended; success_of is {bus: bool}. A failed start is left to the keeper."""
        for bus in plan.whole:
            keeper = self._keepers[bus]
            keeper.hold(False)
            if plan.action in ("start", "restart"):
                keeper.start_wanted()

    def rows(self, now, bus_reports, board_details, system, snapshot):
        """The status rows. bus_reports: {bus: [Report]}; board_details: {board: (level, text,
        values)} from the board collector; system: SystemReading or None."""
        readings = [
            self._with_details(
                self._trackers[bus].reading(now, self._keepers[bus].note, bus_reports.get(bus, ())),
                board_details,
            )
            for bus in self._order
        ]
        return self._summary.rows(readings, system, snapshot)

    @staticmethod
    def _with_details(reading, details):
        health = reading.health
        if not (health and details):
            return reading
        boards = tuple(_detailed(b, details) for b in health.boards)
        return replace(reading, health=replace(health, boards=boards))


def _detailed(board, details):
    found = details.get(board.name)
    if not found:
        return board
    level, text, values = found
    return replace(board, extra_level=level, extra_text=text, extra_values=values)
