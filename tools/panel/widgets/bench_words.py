"""The words of the Bench screen, as rich Text. Plain classes: tested without a terminal."""

from rich.text import Text


class BenchWords:
    """Readings, limits and reasons.

    Example:
        BenchWords.limits(board)  # "motor2 at most 0.4 duty"
    """

    @staticmethod
    def limits(board) -> str:
        """The limits of the boxes, as "motor2 at most 0.4 duty"."""
        if board is None:
            return ""
        return "\n".join(f"{b.name} at most {b.max:.3g} {b.unit}" for b in board.boxes)

    @staticmethod
    def readings(board) -> Text:
        """The run and the lines of the chosen board: what is wrong in red, what runs in green."""
        text = Text()
        if board is None:
            return text.append("no readings", "dim")
        for number, line in enumerate(filter(None, (BenchWords.run(board), *board.lines))):
            style = ""
            bad = "LIMIT" in line or "OLD" in line or line.startswith("no ")
            if bad or "refused" in line or (line.startswith("board ") and " not ready" in line):
                style = "red"
            elif line.startswith("running") and board.active:
                style = "green"
            text.append("\n" if number else "")
            text.append(line.replace("  seq", "\n" + " " * 10 + "seq", 1), style)
        return text

    @staticmethod
    def run(board) -> str:
        """The run of a board as the bench node tells it: time left and who commands the board,
        or how the last run ended."""
        if board is None:
            return ""
        source = f", source {board.source}" if board.source else ""
        if board.active:
            return f"running, {board.remaining:.1f} s left{source}"
        return f"last run {board.outcome}{source}" if board.outcome else source.lstrip(", ")

    @staticmethod
    def reason(message, view, board) -> Text:
        """One line, the most important first: a refusal of the last command, why the bench is
        shut, why a command would be refused now, and why the bench node refused or stopped the last
        run."""
        if message:
            return Text(message, "bold red")
        if view.problem:
            return Text(view.problem, "red")
        if view.blocker:
            return Text(view.blocker, "yellow")
        if board is not None and board.outcome.startswith("refused"):
            return Text(board.outcome, "red")
        if board is not None and board.outcome.startswith("stopped: "):
            return Text(board.outcome, "yellow")
        return Text("ready. The duties go out raw: lift the wheels, keep clear of the arm.", "dim")
