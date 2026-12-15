"""The verdict on the computers: silent, under-voltage, throttled, hot. Plain Python, no ROS."""

from dataclasses import dataclass

from rover_health.rules.limit_band import BandJudge, LimitBand
from rover_health.rules.verdict import ERROR, OK, WARN, Problem, Row, Verdicts, show

ORDER = ("silent", "under_voltage", "throttled", "hot")


@dataclass(frozen=True)
class ComputerLimits:
    """The band and timeout of configs/health/limits.yaml.

    Example:
        ComputerLimits(cpu_temperature=LimitBand(70.0, 80.0, 3.0), silent_timeout=5.0)
    """

    cpu_temperature: LimitBand  # degC
    silent_timeout: float  # s without a reading

    @classmethod
    def read(cls, read):
        """The limits from parameters, by name; `read` gives a value by name."""
        return cls(LimitBand.read(read, "cpu_temperature"), float(read("silent_timeout")))


@dataclass(frozen=True)
class ComputerReading:
    """The numbers of a ComputerReadings message that the verdict shows or judges."""

    cpu_temperature: float  # degC
    throttled: bool
    under_voltage: bool
    under_voltage_since_boot: bool
    load_1m: float
    memory_used: float  # 0 to 1
    disk_used: float  # 0 to 1
    uptime: float  # s


@dataclass(frozen=True)
class ComputerFacts:
    """A computer's name, its latest reading (None before the first) and its age in s."""

    name: str
    reading: ComputerReading | None
    age: float  # infinite when no reading came


class ComputerRules:
    """Judges the facts of the watched computers into rows: the domain, then one for each.

    Keeps one BandJudge for each computer, so a temperature clears only past its margin.

    Example:
        rows = ComputerRules(limits).judge([ComputerFacts("pi", reading, 0.5)])
        rows[0].values["state"]  # ok, hot, throttled, under_voltage, silent
    """

    def __init__(self, limits):
        self._limits = limits
        self._judges = {}

    def judge(self, computers):
        """The rows for a list of ComputerFacts."""
        if not computers:
            return [Row("health/computers", OK, "no computer is watched", {"state": "ok"})]
        found = [(facts, self._problems(facts)) for facts in computers]
        everything = [
            Problem(p.state, p.level, f"{facts.name}: {p.reason}", p.part)
            for facts, problems in found
            for p in problems
        ]
        verdict = Verdicts.pick(everything, ORDER, ok_reason="every computer is inside its limits")
        rows = [Row("health/computers", verdict.level, verdict.reason, {"state": verdict.state})]
        rows += [self._row(facts, problems) for facts, problems in found]
        return rows

    def _problems(self, facts):
        limits = self._limits
        if facts.reading is None:
            return [Problem("silent", ERROR, "the computer has never published a reading")]
        if facts.age > limits.silent_timeout:
            return [Problem("silent", ERROR, f"no reading for {facts.age:.1f} s")]
        reading, problems = facts.reading, []
        if reading.under_voltage:
            problems.append(Problem("under_voltage", ERROR, "under-voltage now"))
        elif reading.under_voltage_since_boot:
            problems.append(Problem("under_voltage", WARN, "under-voltage since boot"))
        if reading.throttled:
            problems.append(Problem("throttled", WARN, "throttled now"))
        judge = self._judges.setdefault(facts.name, BandJudge(limits.cpu_temperature))
        level = judge.judge(reading.cpu_temperature)
        if level in (WARN, ERROR):
            limit = limits.cpu_temperature.limit_of(level)
            reason = f"cpu {reading.cpu_temperature:.1f} degC over {limit:.1f} degC"
            problems.append(Problem("hot", level, reason))
        return problems

    @staticmethod
    def _row(facts, problems):
        level = Verdicts.worst([p.level for p in problems])
        message = "; ".join(p.reason for p in problems) or OK
        reading = facts.reading
        values = (
            {"age": show(facts.age, ".1f")}
            if reading is None
            else {
                "cpu_temperature": show(reading.cpu_temperature, ".1f"),
                "load_1m": show(reading.load_1m, ".2f"),
                "memory_used": show(reading.memory_used, ".2f"),
                "disk_used": show(reading.disk_used, ".2f"),
                "uptime": show(reading.uptime, ".0f"),
            }
        )
        return Row(f"health/computers/{facts.name}", level, message, values)
