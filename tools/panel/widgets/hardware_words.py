"""The words of the Hardware screen, as rich Text. Plain classes: tested without a terminal."""

import math

from rich.text import Text

from ..data.hardware_data import DoctorLines
from .run_words import RunWords

GREY = "grey50"
BUS_COLOURS = {
    "ok": "green",
    "error warning": "yellow",
    "error passive": "yellow",
    "bus off": "red",
    "disconnected": "red",
}
BOARD_COLOURS = {
    "healthy": "green",
    "unhealthy": "yellow",
    "lost": "red",
    "stopped": GREY,
    "unknown": GREY,
}
DOCTOR_COLOURS = {"PASS": "green", "WARN": "yellow", "FAIL": "bold red"}
VERDICT_COLOURS = {"ok": "green", "warn": "yellow", "error": "bold red"}
VERDICT_MARKS = {"ok": "●", "warn": "◐", "error": "✗"}
COLUMNS = (("board", 9), ("bus", 5), ("state", 12), ("age", 6), ("hash", 5), ("bits", 13))


class BusWords:
    """Two lines for each CAN bus: its state, and its counters with the boards on it."""

    @classmethod
    def lines(cls, buses) -> Text:
        text = Text(no_wrap=True, overflow="ellipsis")
        for number, bus in enumerate(buses):
            text.append("\n" if number else "")
            text.append_text(cls.bus(bus))
        return text if buses else Text("no CAN health heard yet", GREY)

    @staticmethod
    def bus(bus) -> Text:
        colour = GREY if bus.stale else BUS_COLOURS.get(bus.state, GREY)
        text = Text(no_wrap=True, overflow="ellipsis")
        text.append("● ", colour)
        text.append(f"{bus.name}  ", "bold" if not bus.stale else GREY)
        text.append(f"{bus.state}", colour)
        if bus.bitrate:
            text.append(f"  {bus.bitrate / 1000:g} kbit/s", "dim")
        if not bus.stale and not bus.driver:
            text.append("  driver lost", "bold red")
        elif not bus.stale:
            text.append(f"  load {bus.load * 100:.0f} %", "dim")
        base = GREY if bus.stale else ""
        text.append("\n  errors ", "dim")
        text.append(str(bus.errors), base or ("yellow" if bus.errors else ""))
        text.append("  send failed ", "dim")
        text.append(str(bus.send_failed), base or ("yellow" if bus.send_failed else ""))
        text.append("  dropped ", "dim")
        text.append(str(bus.dropped), base or ("yellow" if bus.dropped else ""))
        if bus.strangers and not bus.stale:  # frames of a node that is in no config
            text.append("  unknown " + " ".join(f"0x{x:03X}" for x in bus.strangers[:3]), "yellow")
        else:
            text.append("  " + " ".join(bus.boards), "dim")
        return text


class BoardWords:
    """The cells of a board row."""

    @staticmethod
    def cells(row) -> tuple:
        colour = GREY if row.stale else BOARD_COLOURS.get(row.state, GREY)
        base = GREY if row.stale else ""
        age = "—" if row.age is None else f"{row.age:.2f}s"
        if row.hash_ok is None:
            hash_cell = Text("—", GREY)
        else:
            hash_cell = Text(
                "ok" if row.hash_ok else "DIFF", base or ("green" if row.hash_ok else "bold red")
            )
        bits = ", ".join(row.bits) or "—"
        return (
            Text(row.name, base or "bold"),
            Text(row.bus, GREY if row.stale else "dim"),
            Text(f"● {row.state}", colour),
            Text(age, base),
            hash_cell,
            Text(
                RunWords.cut(bits, COLUMNS[-1][1] - 1),
                GREY if row.stale or not row.bits else "yellow",
            ),
            Text(
                row.sensors or "—",
                base or ("red" if "✗" in row.sensors else "" if row.sensors else GREY),
            ),
        )


class PowerWords:
    """The power box: its temperature and humidity."""

    @staticmethod
    def lines(power) -> Text:
        if not power.known:
            return Text("no power box readings", GREY)
        text = Text(no_wrap=True, overflow="ellipsis")
        text.append(
            f"{power.temperature:.1f} °C  {power.humidity:.0f} %RH", GREY if power.stale else ""
        )
        return text


class ComputerWords:
    """One line for each computer: temperature, load and what is wrong."""

    @classmethod
    def lines(cls, computers) -> Text:
        text = Text(no_wrap=True, overflow="ellipsis")
        for number, row in enumerate(computers):
            text.append("\n" if number else "")
            text.append_text(cls.line(row))
        return text if computers else Text("no computers", GREY)

    @staticmethod
    def line(row) -> Text:
        text = Text(no_wrap=True, overflow="ellipsis")
        if not row.known:
            text.append(f"{row.name:<6} ", "bold")
            text.append("not heard", GREY)
            return text
        base = GREY if row.stale else ""
        text.append(f"{row.name:<6} ", base or "bold")
        warm = "  —" if row.temperature is None else f"{row.temperature:3.0f}"
        text.append(f"{warm}°C  ", base)
        text.append(f"{row.load:4.2f}  ", base)
        if row.throttled:
            text.append("slow ", GREY if row.stale else "bold yellow")
        if row.under_voltage:
            text.append("UV now", GREY if row.stale else "bold red")
        elif row.was_under_voltage:
            text.append("UV was", GREY if row.stale else "yellow")
        return text


class HealthWords:
    """The verdict of rover_health on the rover, then one line for each domain with its reason."""

    @classmethod
    def lines(cls, health) -> Text:
        if not health.level:
            return Text("no health verdict heard: start the health process (F2)", GREY)
        text = Text(no_wrap=True, overflow="ellipsis")
        rows = [
            ("rover", health.level, health.reason),
            *((r.name, r.level, r.reason) for r in health.rows),
        ]
        for number, (name, level, reason) in enumerate(rows):
            colour = GREY if health.stale else VERDICT_COLOURS.get(level, GREY)
            text.append("\n" if number else "")
            text.append(f"{VERDICT_MARKS.get(level, '○')} {name:<10}", colour)
            text.append(reason, GREY if health.stale or level == "stale" else "")
        return text


class JointWords:
    """Whether the joint states go out, then each joint: angle, speed, age of its data and what is
    wrong. `steering` in degrees, `drive` in radians: a wheel turns on and on."""

    @classmethod
    def lines(cls, joints) -> Text:
        if not joints.level:
            return Text("no joint health heard: start the joints process (F2)", GREY)
        text = Text(no_wrap=True, overflow="ellipsis")
        colour = GREY if joints.stale else VERDICT_COLOURS.get(joints.level, GREY)
        words = "no longer heard" if joints.stale else joints.words.replace("_", " ")
        text.append(f"{VERDICT_MARKS.get(joints.level, '○')} joint states ", colour)
        text.append(words, GREY if joints.stale else "")
        for row in joints.rows:
            text.append("\n")
            text.append_text(cls._line(row, joints.stale))
        return text

    @classmethod
    def _line(cls, row, stale) -> Text:
        colour = GREY if stale else VERDICT_COLOURS.get(row.level, GREY)
        text = Text(f"{VERDICT_MARKS.get(row.level, '○')} ", colour)
        text.append(f"{row.name.replace('_', ' '):<9}", GREY if stale else "bold")
        if row.age is not None or row.angle is not None:
            steer = row.name.endswith("steer")
            scale, unit = (180 / math.pi, "°") if steer else (1.0, " rad")
            numbers = cls._number(row.angle, scale, unit, 7) + cls._number(
                row.speed, scale, unit + "/s", 7
            )
            text.append(numbers + cls._number(row.age, 1.0, " s", 6, 2), GREY if stale else "")
        text.append("  " + row.reason, colour)
        return text

    @staticmethod
    def _number(value, scale, unit, width, digits=1) -> str:
        shown = "—" if value is None else f"{value * scale:.{digits}f}"
        return f"{shown:>{width}}{unit:<{4 if unit[0] == ' ' else 1}}"


class DoctorWords:
    """The lines of `rover can doctor`, PASS green, WARN yellow, FAIL red; as many as fit."""

    @classmethod
    def lines(cls, doctor, room) -> Text:
        if doctor.running:
            return Text("running rover can doctor ...", "yellow")
        if not doctor.lines:
            return Text(
                "D runs `rover can doctor`: a checklist, each line PASS, WARN or FAIL", GREY
            )
        shown = list(doctor.lines)
        if len(shown) > room:  # drop the PASS lines first: WARN and FAIL with their fixes matter
            passes = sum(1 for x in shown if DoctorLines.level(x) == "PASS")
            rest = [x for x in shown if DoctorLines.level(x) != "PASS"]
            shown = rest[: max(1, room - 1)]
            hidden = len(doctor.lines) - len(shown)
            shown.append(f"... {hidden} more lines ({passes} PASS)")
        text = Text(no_wrap=True, overflow="ellipsis")
        for number, line in enumerate(shown):
            level = DoctorLines.level(line)
            text.append("\n" if number else "")
            text.append(line, DOCTOR_COLOURS.get(level, "dim" if not level else ""))
        return text
