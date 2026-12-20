"""The words and marks of the panel, as rich Text. Plain classes: tested without a terminal."""

from rich.text import Text

from ..data.snapshot import DOWN, PARTLY, UP, WAITING, Snapshot

BLOCKS = "▁▂▃▄▅▆▇█"
MARKS = {
    UP: ("●", "green"),
    PARTLY: ("◐", "yellow"),
    WAITING: ("·", "grey50"),
    DOWN: ("○", "grey50"),
}
STATE_WORDS = {UP: "up", PARTLY: "partly", WAITING: "waiting", DOWN: "down"}
BUS_MARKS = {"up": ("●", "green"), "down": ("●", "red"), "unknown": ("○", "grey50")}
BATTERY_STYLES = {"ok": "green", "warn": "yellow", "bad": "red"}
EVENT_STYLES = {"ok": "green", "warn": "yellow", "bad": "red", "info": ""}


class Spark:
    """A line of blocks for the last values.

    Example:
        >>> Spark.line([1, 2, 3, 4], 4)
        '▁▃▆█'
    """

    @staticmethod
    def line(values, width) -> str:
        values = list(values)[-width:]
        if not values:
            return ""
        low, high = min(values), max(values)
        span = (high - low) or 1.0
        return "".join(BLOCKS[round((v - low) / span * (len(BLOCKS) - 1))] for v in values)


class Clock:
    """Seconds as m:ss or h:mm:ss."""

    @staticmethod
    def text(seconds) -> str:
        seconds = int(seconds)
        hours, rest = divmod(seconds, 3600)
        minutes, secs = divmod(rest, 60)
        return f"{hours}:{minutes:02d}:{secs:02d}" if hours else f"{minutes}:{secs:02d}"


class TopBarText:
    """The line at the top of every screen.

    Example:
        >>> TopBarText.line(snapshot).plain
        'laptop·10   ● BRAKE ON   24.6 V 82 % ▃▅▆  CAN ●0 ●1  ●●◐○  ● REC 0:12  12:03:44'
    """

    @classmethod
    def line(cls, snap: Snapshot) -> Text:
        text = Text(" ")
        where = "·".join(w for w in (snap.computer or "rover", snap.simulator, snap.domain) if w)
        text.append(where, "bold")
        text.append("  ")
        if snap.problem:  # no ROS at all: nothing below is true, say it first
            text.append(" ✗ NO ROS ", "bold white on red")
            text.append("  ")
        text.append_text(cls.brake(snap.brake))
        text.append("  ")
        text.append_text(cls.battery(snap))
        text.append("  CAN ", "dim")
        text.append_text(cls.buses(snap))
        text.append("  ")
        text.append_text(cls.processes(snap))
        text.append("  ")
        text.append_text(cls.recording(snap))
        text.append(f"  {snap.clock}", "bold")
        return text

    @staticmethod
    def brake(brake) -> Text:
        if brake is None:
            return Text(" brake ? ", "bold black on grey50")
        if brake:
            return Text(" ● BRAKE ON ", "bold white on red")
        return Text(" ○ brake off ", "bold black on green")

    @staticmethod
    def battery(snap) -> Text:
        battery = snap.battery
        if not battery.known:
            return Text("no battery", "grey50")
        text = Text()
        colour = BATTERY_STYLES[battery.level]
        text.append(f"{battery.volts:.1f} V", f"bold {colour}")
        text.append(" " + Spark.line(battery.volts_trace.values, 8), colour)
        return text

    @staticmethod
    def buses(snap) -> Text:
        text = Text()
        for bus in snap.buses:
            mark, colour = BUS_MARKS[bus.state]
            text.append(mark, colour)
            text.append(bus.name[-1:] if bus.name.startswith("can") else bus.name, "dim")
            text.append(" ")
        return text if snap.buses else Text("-", "grey50")

    @staticmethod
    def processes(snap) -> Text:
        text = Text()
        for process in snap.processes:
            mark, colour = MARKS[process.state]
            text.append(mark, colour)
        return text if snap.processes else Text("-", "grey50")

    @staticmethod
    def recording(snap) -> Text:
        if snap.recording.on:
            return Text(f"● REC {Clock.text(snap.recording.seconds)}", "bold red")
        return Text("○ rec", "grey50")


class ProcessWords:
    """A process as the cells of a table row."""

    @staticmethod
    def name(process) -> Text:
        return Text(" " * process.depth + process.name)

    @staticmethod
    def state(process) -> Text:
        mark, colour = MARKS[process.state]
        return Text(f"{mark} {STATE_WORDS[process.state]}", colour)

    @staticmethod
    def computer(process) -> str:
        """Where it runs, cut to fit the narrow column."""
        return process.computer if len(process.computer) <= 7 else process.computer[:6] + "…"

    @staticmethod
    def detail(process) -> str:
        parts = [process.computer, process.detail, process.since]
        return "  ".join(p for p in parts if p)


class EventWords:
    """The events, newest last, one line each. A line with ♪ says why a sound was played."""

    @staticmethod
    def lines(events) -> Text:
        text = Text(no_wrap=True, overflow="ellipsis")
        for number, event in enumerate(events):
            text.append("\n" if number else "")
            text.append(event.when + " ", "dim")
            text.append(event.text, EVENT_STYLES.get(event.kind, ""))
        return text


class WheelWords:
    """The two lines of a wheel box."""

    @staticmethod
    def lines(wheel) -> Text:
        grey = "grey50"
        text = Text()
        text.append("angle ", "dim")
        text.append(
            WheelWords._number(wheel.angle, "{:+6.1f}°", wheel.fresh),
            "bold cyan" if wheel.fresh else grey,
        )
        text.append(" → ", "dim")
        text.append(WheelWords._number(wheel.angle_target, "{:+6.1f}°", True), "cyan")
        text.append("\nspeed ", "dim")
        text.append(
            WheelWords._number(wheel.speed, "{:+5.2f}", wheel.fresh),
            "bold green" if wheel.fresh else grey,
        )
        text.append(" → ", "dim")
        text.append(WheelWords._number(wheel.speed_target, "{:+5.2f}", True), "green")
        text.append(" m/s", "dim")
        return text

    @staticmethod
    def _number(value, form, known) -> str:
        if known and value is not None:
            return form.format(value)
        return "—".rjust(len(form.format(0.0)))


class ArmWords:
    """The two lines of the box of an arm board. What does not fit its width is left out."""

    GREY = "grey50"

    @classmethod
    def lines(cls, arm, width) -> Text:
        if not arm.motors:
            return cls._axis(arm)
        rows = [cls._motor(m, arm.fresh, width) for m in arm.motors]
        if len(rows) == 1:
            rows.append(cls._switches(arm.motors[0], arm.fresh))
        return Text("\n").join(rows)

    @classmethod
    def _axis(cls, arm) -> Text:
        good = arm.axis == "closed loop"
        style = "bold green" if good else "bold red" if "error" in arm.axis else "yellow"
        text = Text()
        text.append(arm.axis or "not heard", style if arm.axis else cls.GREY)
        text.append("\n→ ", "dim")
        if arm.asked is None:
            return text.append("at rest", cls.GREY)
        return text.append(f"{arm.asked:+.2f} rad/s", "cyan")

    @classmethod
    def _motor(cls, motor, fresh, width) -> Text:
        text = Text()
        text.append(f"{motor.name} ", "dim")
        place = "—" if motor.place is None else f"{motor.place:.0f}"
        amps = "—" if motor.amps is None else f"{motor.amps:.1f}A"
        text.append(f"{place:>6}", "bold cyan" if fresh else cls.GREY)
        text.append(f" {amps:>5}", "bold green" if fresh else cls.GREY)
        if motor.pressed and width >= len(text.plain) + 5:
            text.append(f" END{motor.pressed[0]}", "bold red")
        elif motor.asked is not None and width >= len(text.plain) + 8:
            text.append(f" → {motor.asked:+.2f}", "white")
        return text

    @classmethod
    def _switches(cls, motor, fresh) -> Text:
        if not fresh:
            return Text("not heard", cls.GREY)
        if motor.pressed:
            return Text("end switch " + " ".join(map(str, motor.pressed)), "bold red")
        return Text("ends free", "dim")


class CommandWords:
    """The command box: mode, speed scale, who drives, the command and the keys."""

    KEYS = (("forward", "W"), ("left", "A"), ("back", "S"), ("right", "D"))

    @classmethod
    def lines(cls, command) -> Text:
        text = Text()
        text.append("mode   ", "dim")
        text.append(command.mode or "?", "bold magenta")
        text.append("\n       ", "dim")
        for number, name in enumerate(command.modes, 1):
            style = "bold magenta" if name == command.mode else "dim"
            text.append(f"{number} ", style)
        text.append("\nscale  ", "dim")
        text.append(f"{command.scale * 100:.0f} %", "bold")
        text.append("  + -", "dim")
        text.append("\nsource ", "dim")
        text.append(command.source, "bold yellow" if command.source == "joystick" else "bold")
        text.append("  J", "dim")
        text.append(f"\nvx {command.vx:+.2f} vy {command.vy:+.2f} wz {command.wz:+.2f}\n")
        for name, letter in cls.KEYS:
            held = name in command.held
            text.append(f" {letter} ", "bold black on green" if held else "dim reverse")
            text.append(" ")
        return text


class BatteryWords:
    """The battery box: the voltage and the current."""

    @staticmethod
    def lines(battery, width) -> Text:
        if not battery.known:
            return Text("battery: no readings", "grey50")
        text = Text()
        low = battery.level != "ok"
        style = f"bold {BATTERY_STYLES[battery.level]}" if low else "bold cyan"
        text.append(f"{battery.volts:.1f} V {'LOW ' if low else ''}", style)
        text.append(f"{battery.amps:+.1f} A", "bold magenta")
        return text
