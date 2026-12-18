"""The words of the Bench screen, as rich Text. Plain classes: tested without a terminal."""

from rich.text import Text

from ..data.bench_data import DUTY

LOOPS_NEED = "Angle and speed needs the loops process: press U to start it."


class BenchWords:
    """Readings, limits and reasons.

    Example:
        BenchWords.limits(view)  # "max duty 0.4 either way"
    """

    @staticmethod
    def limits(view) -> str:
        if view.mode == DUTY:
            return (
                f"max duty {view.max_duty:g} either way\nkeys: P stop. Only the buttons run a motor"
            )
        return f"angle at most {view.steer_limit_deg:g} deg, speed {view.max_wheel_speed:g} rad/s"

    @staticmethod
    def readings(wheel) -> Text:
        """The lines of the chosen wheel: what is wrong in red, what runs in green."""
        text = Text()
        if wheel is None:
            return text.append("no wheel", "dim")
        for number, line in enumerate(wheel.lines):
            style = ""
            if "LIMIT" in line or "OLD" in line or line.startswith(("no ", "board     not")):
                style = "red"
            elif line.startswith(("running", "setpoint")) and wheel.active:
                style = "green"
            text.append("\n" if number else "")
            text.append(line.replace("  seq", "\n" + " " * 10 + "seq", 1), style)
        return text

    @staticmethod
    def brake(view) -> Text:
        if view.brake is None:
            return Text("brake not heard", "yellow")
        if view.brake:
            return Text("BRAKE ENGAGED" + BenchWords._answer(view), "red")
        return Text("brake released" + BenchWords._answer(view), "green")

    @staticmethod
    def _answer(view) -> str:
        return f" ({view.brake_answer})" if view.brake_answer else ""

    @staticmethod
    def reason(message, view, loops_up) -> Text:
        """One line, the most important first: a refusal of the last command, why the bench is
        shut, why a command would be refused now, and what the loops mode needs."""
        if message:
            return Text(message, "bold red")
        if view.problem:
            return Text(view.problem, "red")
        if view.mode != DUTY and not loops_up:
            return Text(LOOPS_NEED, "yellow")
        if view.blocker:
            return Text(view.blocker, "yellow")
        return Text("ready. Lift the wheels before the first run.", "dim")
