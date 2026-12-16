"""The verdict on the battery and the power box. Plain Python, no ROS.

The states, worst level first and then in this order, as in HEALTH.md:

  link_lost       no packet from the power box within packet_timeout
  bms_silent      the box answers, the BMS does not
  bms_fault       a charge or discharge MOSFET is off
  low_battery     pack voltage or charge under its band
  hot             a cell or the box over its band
  cell_imbalance  the gap between the cells over its limit
  humid           the box humidity over its limit
"""

import math

from rover_health.rules.limit_band import BandJudge
from rover_health.rules.verdict import ERROR, NOT_AVAILABLE, OK, WARN, Problem, Row, Verdicts, show

ORDER = ("link_lost", "bms_silent", "bms_fault", "low_battery", "hot", "cell_imbalance", "humid")
STALE_TEXT = "stale"
ALL_GOOD = "all readings inside their limits"


def _valid(numbers):
    return [n for n in numbers if not math.isnan(n)]


class PowerRules:
    """Judges PowerFacts into rows: the domain first, then the battery, the box and the link.

    Keeps one BandJudge for each band, so a level clears only past its margin.

    Example:
        rows = PowerRules(limits).judge(PowerFacts(battery, box, age=0.4))
        rows[0].values["state"]  # ok, low_battery, link_lost, ...
    """

    def __init__(self, limits):
        self._limits = limits
        self._judges = {
            name: BandJudge(getattr(limits, name))
            for name in (
                "voltage",
                "soc",
                "cell_gap",
                "cell_temperature",
                "box_temperature",
                "humidity",
            )
        }

    def judge(self, facts):
        """The rows for facts."""
        if facts.box is None or facts.battery is None or facts.age > self._limits.packet_timeout:
            return self._lost(facts)
        problems = self._box_problems(facts.box)
        silent = self._silent(facts.battery, facts.box)
        if silent:
            problems.append(silent)
        elif facts.battery.bms_age >= 0:
            problems += self._battery_problems(facts.battery)
        verdict = Verdicts.pick(problems, ORDER, ok_reason=ALL_GOOD)
        message = verdict.reason
        if facts.box.buzzer_alarm:
            message += f"; buzzer alarm {facts.box.buzzer_alarm} is sounding"
        return [
            Row("health/power", verdict.level, message, {"state": verdict.state}),
            self._battery_row(facts, problems, bool(silent)),
            self._box_row(facts, problems),
            self._link_row(facts, problems),
        ]

    # ---- problems

    def _lost(self, facts):
        if math.isinf(facts.age):
            reason = "the power box has never sent a packet"
        else:
            reason = f"no packet from the power box for {facts.age:.1f} s"
        problem = Problem("link_lost", ERROR, reason, "link")
        stale = {"state": STALE_TEXT}
        return [
            Row("health/power", ERROR, reason, {"state": "link_lost"}),
            Row("health/power/battery", OK, STALE_TEXT, {"voltage": STALE_TEXT, "soc": STALE_TEXT}),
            Row("health/power/power_box", OK, STALE_TEXT, {"temperature": STALE_TEXT, **stale}),
            Row("health/power/link", problem.level, reason, {"age": show(facts.age, ".1f")}),
        ]

    def _silent(self, battery, box):
        limits = self._limits
        age = battery.bms_age
        if math.isnan(age):
            return None
        if age < 0 and box.uptime > limits.bms_start_grace:
            return Problem(
                "bms_silent", ERROR, "the BMS has never answered the power box", "battery"
            )
        if age > limits.bms_timeout:
            reason = f"the BMS has not answered the power box for {age:.1f} s"
            return Problem("bms_silent", ERROR, reason, "battery")
        return None

    def _box_problems(self, box):
        problems = []
        level = self._judges["box_temperature"].judge(box.temperature)
        if level in (WARN, ERROR):
            band = self._limits.box_temperature
            reason = (
                f"box temperature {box.temperature:.1f} degC over {band.limit_of(level):.1f} degC"
            )
            problems.append(Problem("hot", level, reason, "power_box"))
        if self._judges["humidity"].judge(box.humidity) == WARN:
            reason = (
                f"box humidity {box.humidity:.0f} %RH over {self._limits.humidity.warn:.0f} %RH"
            )
            problems.append(Problem("humid", WARN, reason, "power_box"))
        return problems

    def _battery_problems(self, battery):
        problems = []
        for name, value, text, form in (
            ("voltage", battery.voltage, "pack voltage {v} V under {limit} V", ".1f"),
            ("soc", battery.soc, "charge {v} under {limit}", ".2f"),
        ):
            level = self._judges[name].judge(value)
            if level in (WARN, ERROR):
                limit = getattr(self._limits, name).limit_of(level)
                reason = text.format(v=format(value, form), limit=format(limit, form))
                problems.append(Problem("low_battery", level, reason, "battery"))
        problems += self._mosfets(battery) + self._cells(battery)
        return problems

    @staticmethod
    def _mosfets(battery):
        off = [
            n
            for n, v in (("charge", battery.charge_mos), ("discharge", battery.discharge_mos))
            if v == 0
        ]
        if not off:
            return []
        return [Problem("bms_fault", ERROR, f"the {' and '.join(off)} MOSFET is off", "battery")]

    def _cells(self, battery):
        problems = []
        cells = _valid(battery.cell_voltages)
        if len(cells) >= 2:
            gap = max(cells) - min(cells)
            if self._judges["cell_gap"].judge(gap) == WARN:
                reason = f"cell gap {gap:.2f} V over {self._limits.cell_gap.warn:.2f} V"
                problems.append(Problem("cell_imbalance", WARN, reason, "battery"))
        hottest = _valid(battery.cell_temperatures)
        if hottest:
            level = self._judges["cell_temperature"].judge(max(hottest))
            if level in (WARN, ERROR):
                limit = self._limits.cell_temperature.limit_of(level)
                reason = f"cell temperature {max(hottest):.1f} degC over {limit:.1f} degC"
                problems.append(Problem("hot", level, reason, "battery"))
        return problems

    # ---- rows

    @staticmethod
    def _part(problems, part):
        own = [p for p in problems if p.part == part]
        return Verdicts.worst([p.level for p in own]), "; ".join(p.reason for p in own) or OK

    def _battery_row(self, facts, problems, silent):
        battery = facts.battery
        level, message = self._part(problems, "battery")
        if silent or battery.bms_age < 0:
            values = {"bms_age": show(battery.bms_age, ".1f")}
            values |= dict.fromkeys(("voltage", "current", "soc", "cell_gap"), NOT_AVAILABLE)
            return Row("health/power/battery", level, message, values)
        cells = _valid(battery.cell_voltages)
        gap = max(cells) - min(cells) if len(cells) >= 2 else math.nan
        temperatures = _valid(battery.cell_temperatures)
        values = {
            "voltage": show(battery.voltage, ".1f"),
            "current": show(battery.current, ".1f"),
            "soc": show(battery.soc, ".2f"),
            "cell_gap": show(gap, ".2f"),
            "cell_temperature": show(max(temperatures, default=math.nan), ".1f"),
            "bms_age": show(battery.bms_age, ".1f"),
        }
        return Row("health/power/battery", level, message, values)

    def _box_row(self, facts, problems):
        level, message = self._part(problems, "power_box")
        values = {
            "temperature": show(facts.box.temperature, ".1f"),
            "humidity": show(facts.box.humidity, ".0f"),
        }
        return Row("health/power/power_box", level, message, values)

    def _link_row(self, facts, problems):
        level, message = self._part(problems, "link")
        box = facts.box
        values = {
            "age": show(facts.age, ".1f"),
            "link_loss": show(box.link_loss, ".2f"),
            "wifi_rssi": str(box.wifi_rssi),
            "buzzer_alarm": str(box.buzzer_alarm),
            "uptime": show(box.uptime, ".0f"),
        }
        return Row("health/power/link", level, message, values)
