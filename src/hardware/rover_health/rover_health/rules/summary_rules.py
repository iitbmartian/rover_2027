"""One verdict for the rover from the verdicts of its domains. Plain Python, no ROS."""

from dataclasses import dataclass

from rover_health.rules.verdict import (
    ERROR,
    OK,
    RANK,
    STALE,
    WARN,
    Problem,
    Row,
    Verdict,
    Verdicts,
)

# board states of rover_msgs/BoardHealth
BOARD_UNHEALTHY, BOARD_LOST = 2, 3
NOT_RUNNING = "not running"
# bus states of CanHealth that stop the traffic; error warning and error passive only warn, as in
# can_summary.py of rover_can_supervisor
BUS_DOWN = ("bus off", "not connected")


@dataclass(frozen=True)
class SummaryLimits:
    """Which domains must run, and how old a domain's verdict may be.

    Example:
        SummaryLimits(required=("power", "computers"), summary_timeout=5.0)
    """

    required: tuple  # domain names whose silence is an error
    summary_timeout: float  # s


@dataclass(frozen=True)
class DomainFacts:
    """The first status of a domain's diagnostic array: level, state, message and age in s.

    level is None, and age infinite, when the domain never published.
    """

    name: str
    level: str | None
    state: str
    message: str
    age: float


@dataclass(frozen=True)
class CanFacts:
    """The numbers of a CanHealth message that decide its level."""

    connected: bool
    bus_state: str
    driver_alive: bool
    boards: tuple  # of (name, BoardHealth state, reason)


class CanVerdict:
    """CanHealth has no level of its own, so one is made from its facts. Holds no state.

    Example:
        >>> CanVerdict.of(CanFacts(True, "ok", True, (("fl", 1, ""),))).state
        'ok'
    """

    @staticmethod
    def of(facts):
        """The Verdict of a bus: not connected, a bus state, a driver, a lost board, or ok.

        A manager that is not connected is one problem: its bus state is not judged as well.
        """
        problems = []
        if not facts.connected:
            problems.append(Problem("not_connected", ERROR, "the manager is not connected"))
        if facts.connected and facts.bus_state in BUS_DOWN:
            problems.append(Problem("bus_error", ERROR, f"bus state {facts.bus_state}"))
        elif facts.connected and facts.bus_state != "ok":
            problems.append(Problem("bus_warning", WARN, f"bus state {facts.bus_state}"))
        if not facts.driver_alive:
            problems.append(
                Problem("driver_lost", ERROR, "the driver's diagnostics are not arriving")
            )
        for name, state, reason in facts.boards:
            if state in (BOARD_UNHEALTHY, BOARD_LOST):
                problems.append(
                    Problem("board_unhealthy", ERROR, f"board {name}: {reason or 'lost'}")
                )
        order = ("not_connected", "bus_error", "driver_lost", "board_unhealthy", "bus_warning")
        return Verdicts.pick(problems, order, ok_reason="bus and boards are healthy")


class SummaryRules:
    """Judges the domains into rows: health/summary first, then one for each domain.

    A required domain that is silent is an error. An optional one that is silent is stale, shown as
    not running, and does not count toward the worst level.

    Example:
        rows = SummaryRules(limits).judge([DomainFacts("power", "ok", "ok", "fine", 0.5)])
    """

    def __init__(self, limits):
        self._limits = limits

    def judge(self, domains):
        """The rows for a list of DomainFacts."""
        if not domains:
            return [Row("health/summary", ERROR, "no domain reports", {"state": "silent"})]
        rows, problems = [], []
        for facts in domains:
            row, counted = self._domain(facts)
            rows.append(row)
            if counted and row.level != OK:
                state = f"{facts.name}:{row.values['state']}"
                problems.append(Problem(state, row.level, f"{facts.name}: {row.message}"))
        verdict = self._top(domains, problems)
        top = Row("health/summary", verdict.level, verdict.reason, {"state": verdict.state})
        return [top, *rows]

    def _domain(self, facts):
        name = f"health/summary/{facts.name}"
        silent = facts.level is None or facts.age > self._limits.summary_timeout
        if not silent:
            return Row(name, facts.level, facts.message, {"state": facts.state}), True
        if facts.name in self._limits.required:
            how = "never reported" if facts.level is None else f"no report for {facts.age:.1f} s"
            return Row(name, ERROR, how, {"state": "silent"}), True
        return Row(name, STALE, NOT_RUNNING, {"state": "not_running"}), False

    @staticmethod
    def _top(domains, problems):
        if problems:
            order = tuple(p.state for p in problems)
            return Verdicts.pick(problems, order)
        running = [d.name for d in domains if d.level is not None and RANK.get(d.level, 0) == 0]
        return Verdict("ok", OK, f"{', '.join(running)} ok" if running else "nothing is running")
