"""The cells and lines of the Params screen, as rich Text."""

from rich.text import Text

from ..data.params_data import KIND_WORDS, ParamWords

KIND_STYLES = {"live": "green", "restart": "yellow", "CAN restart": "red"}
EDIT = "bold yellow"


class ParamCells:
    """One row of the values table, and the branch lines of the tree."""

    @staticmethod
    def row(row, edit, conflict, said) -> tuple:
        """(name, value, rover, file, kind) for the table."""
        mark = "!" if conflict else ("*" if edit else " ")
        name = Text(f"{mark}{row.name}", style=EDIT if edit or conflict else "")
        value = Text(edit.text if edit else ParamWords.show(row.value), style=EDIT if edit else "")
        if said and said.result == "refused":
            value.stylize("red")
        rover = Text(ParamWords.show(row.running), style="yellow" if row.differs else "")
        if row.running is None:
            rover = Text("not run", style="grey50")
        kind = KIND_WORDS[row.kind]
        return (name, value, rover, Text(ParamWords.show(row.value)), Text(kind, KIND_STYLES[kind]))

    @staticmethod
    def branch(line) -> Text:
        twist = ("▸ " if line.folded else "▾ ") if line.foldable else "  "
        text = Text("  " * line.depth + twist + line.name)
        text.append(f" {line.count}", style="grey50")
        if line.edited:
            text.append(" ●", style="yellow")
        return text

    @staticmethod
    def detail(row, edit, conflict, said) -> tuple:
        """Two lines under the table: what the row is, and what happened to it."""
        if row is None:
            return Text(""), Text("")
        by = (
            row.file
            if row.nodes == ("CAN system",)
            else f"{row.file}, used by {', '.join(row.nodes) or 'what reads it at its start'}"
        )
        first = Text(f"{row.name}: {row.comment or 'no meaning written'}")
        second = Text(by, style="grey50")
        if conflict:
            second = Text(
                f"The file was changed meanwhile: it now has {ParamWords.show(row.value)}",
                style="red",
            )
        elif said:
            style = "red" if said.result in ("refused", "not copied") else "green"
            second = Text(ParamWords.result(said), style=style)
        return first, second

    @staticmethod
    def status(working, failure, invalid, problem, summary) -> Text:
        if working:
            return Text(f"{working}...", style="yellow")
        for words, style in ((failure, "red"), (problem, "red"), (invalid, "red")):
            if words:
                return Text(words, style=style)
        return Text(
            summary,
            style="red"
            if summary.startswith("refused") or "not on the rover" in summary
            else "green",
        )
