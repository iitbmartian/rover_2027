"""The log box of the Run screen: the lines, a note when there is no log here, and the filter."""

from textual.binding import Binding
from textual.widgets import Input, RichLog

from .run_words import RunWords


class LogView(RichLog):
    """The lines shown, in colour. `shown` keeps the plain text of each, for tests."""

    DEFAULT_CSS = """
    LogView {
        background: transparent; height: 1fr; scrollbar-size-vertical: 1; overflow-x: hidden;
    }
    """

    def __init__(self, **kwargs):
        super().__init__(
            wrap=True, markup=False, highlight=False, max_lines=2000, min_width=10, **kwargs
        )
        self.following = True
        self.shown = []

    def replace(self, lines):
        self.clear()
        self.shown = []
        self.add(lines)

    def add(self, lines):
        for line in lines:
            self.shown.append(line)
            self.write(RunWords.line(line), scroll_end=self.following)
        del self.shown[: max(0, len(self.shown) - 2000)]

    def follow(self, on):
        self.following = on
        self.auto_scroll = on
        if on:
            self.scroll_end(animate=False)


class FilterInput(Input):
    """The filter line. Esc clears it, Enter keeps it and gives the keys back to the processes."""

    DEFAULT_CSS = """
    FilterInput { height: 1; border: none; padding: 0 1; background: $boost; }
    FilterInput:focus { border: none; }
    """
    BINDINGS = [Binding("escape", "clear_filter", "Clear")]

    def __init__(self, **kwargs):
        super().__init__(placeholder="filter: words in a line", **kwargs)

    def action_clear_filter(self):
        self.value = ""
        self.screen.query_one("#run-tree").focus()
        self.display = False

    def on_input_submitted(self, event):
        event.stop()
        self.screen.query_one("#run-tree").focus()
        self.display = bool(self.value)
