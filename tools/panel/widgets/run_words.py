"""The words of the Run screen, as rich Text. Plain classes: tested without a terminal."""

from rich.text import Text

from .words import ProcessWords

NAME_WIDTH = 22
LOG_STYLES = (("error", "red"), ("fatal", "bold red"), ("warn", "yellow"))


class RunWords:
    """The cells of a tree row and the lines around the log."""

    @staticmethod
    def cut(text, width) -> str:
        return text if len(text) <= width else text[: width - 1] + "…"

    @classmethod
    def cells(cls, row) -> tuple:
        """name, state, computer and time up of a row."""
        process = row.process
        if row.node:
            mark, word, colour = (
                ("●", "running", "green") if row.running else ("✗", "missing", "red")
            )
            name = Text("   ", no_wrap=True)
            name.append(mark + " ", colour)
            name.append(cls.cut(row.node, NAME_WIDTH - 5))
            return name, Text(word, colour), "", ""
        fold = " " if not process.nodes else "▸" if row.folded else "▾"
        name = Text(" " * process.depth + fold + " ", "dim", no_wrap=True)
        name.append(cls.cut(process.name, NAME_WIDTH - process.depth - 2), "bold")
        return name, ProcessWords.state(process), ProcessWords.computer(process), process.since

    @staticmethod
    def detail(process) -> str:
        if process is None:
            return ""
        up = sum(1 for _, running in process.nodes if running)
        parts = [f"{up} of {len(process.nodes)} nodes" if process.nodes else "", process.detail]
        return "  ".join(p for p in parts if p)

    @staticmethod
    def status(following, text, shown, total) -> Text:
        line = Text(no_wrap=True, overflow="ellipsis")
        line.append("● following" if following else "○ paused", "green" if following else "yellow")
        line.append("  L", "dim")
        if text:
            line.append("  filter ", "dim")
            line.append(text, "bold cyan")
            line.append(f"  {shown} of {total} lines", "dim")
        else:
            line.append(f"  {total} lines  / filter", "dim")
        return line

    @staticmethod
    def line(raw) -> Text:
        """A log line, red for errors and yellow for warnings."""
        lowered = raw.lower()
        style = next((style for word, style in LOG_STYLES if word in lowered), "")
        return Text.from_ansi(raw, style=style)
