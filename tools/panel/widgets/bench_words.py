"""The words of the Bench screen, as rich Text. Plain classes: tested without a terminal."""

from rich.text import Text

LOOPS_NEED = "Angle and speed needs the loops process: press U to start it."


class BenchWords:
    """Readings, limits and reasons.

    Example:
        BenchWords.limits(board)  # "drive at most 0.4 duty"
    """

    @staticmethod
    def limits(board) -> str:
        """The limits of the boxes, as "drive at most 0.4 duty"."""
        if board is None:
            return ""
        return "\n".join(f"{b.name} at most {b.max:.3g} {b.unit}" for b in board.boxes)

    @staticmethod
    def readings(board) -> Text:
        """The lines of the chosen board: what is wrong in red, what runs in green."""
        text = Text()
        if board is None:
            return text.append("no readings", "dim")
        for number, line in enumerate(board.lines):
            style = ""
            bad = any(w in line for w in ("LIMIT", "OLD", "LOST", "(stopped")) or line.startswith(
                "no"
            )
            if bad or (line.startswith("board ") and " not ready" in line):
                style = "red"
            elif line.startswith(("running", "setpoint")) and board.active:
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
    def reason(message, view, board, loops_up) -> Text:
        """One line, the most important first: a refusal of the last command, why the bench is
        shut, why a command would be refused now, and what the loops mode needs."""
        if message:
            return Text(message, "bold red")
        if view.problem:
            return Text(view.problem, "red")
        looped = board is not None and not board.timed
        if looped and not loops_up:
            return Text(LOOPS_NEED, "yellow")
        blocker = view.blocker or (board.blocker if board is not None else "")
        if blocker:
            return Text(blocker, "yellow")
        if board is not None and board.loops:
            return Text("ready. Lift the wheels before the first run.", "dim")
        return Text("ready. Keep clear of the arm: its limits and zeros are not set.", "dim")
