"""The topic list of the Topics screen and its filter line."""

from rich.text import Text
from textual.binding import Binding
from textual.widgets import DataTable, Input

from ..data.topics_data import TopicWords
from .words import Spark

SPARK_WIDTH = 8
NAME_WIDTH = 26  # at least: a wide terminal gives the names the rest
OTHERS = 16 + 4 + SPARK_WIDTH + 4 * 2 + 2  # the other columns, the padding and the scrollbar
COLUMNS = ("topic", "type", "hz", "rate")  # the keys of the columns, in the order of a row


class TopicCells:
    """One row of the list: name, type, rate, sparkline."""

    @staticmethod
    def short_type(kind) -> str:
        """geometry_msgs/msg/TwistStamped -> TwistStamped."""
        return kind.rsplit("/", 1)[-1]

    @staticmethod
    def row(topic) -> tuple:
        quiet = not topic.hz
        style = "grey50" if quiet else ""
        return (
            Text(topic.name),
            Text(TopicCells.short_type(topic.type), style="grey50"),
            Text(TopicWords.hz(topic.hz), style=style, justify="right"),
            Text(Spark.line(topic.history, SPARK_WIDTH), style="green" if not quiet else "grey50"),
        )


class TopicTable(DataTable):
    """One row per topic, `names` in order. New rates change cells in place: the scroll stays.

    Example:
        table.show(TopicFilter.apply(topics, "cmd"), keep="/cmd_vel")
    """

    DEFAULT_CSS = "TopicTable { background: transparent; height: 1fr; overflow-x: hidden; }"

    def __init__(self, **kwargs):
        super().__init__(cursor_type="row", zebra_stripes=False, **kwargs)
        self.names, self._seen = (), None

    def on_mount(self):
        widths = (NAME_WIDTH, 16, 4, SPARK_WIDTH)
        for key, label, width in zip(COLUMNS, ("topic", "type", "Hz", "rate"), widths, strict=True):
            self.add_column(label, width=width, key=key)

    def on_resize(self, event):
        column = self.columns.get("topic")
        width = max(NAME_WIDTH, event.size.width - OTHERS)
        if column is not None and column.width != width:
            column.width = width
            self._seen = None  # drawn again with the next list

    def show(self, topics, keep=""):
        cells = [TopicCells.row(t) for t in topics]
        plain = [tuple(c.plain for c in row) for row in cells]
        names = tuple(t.name for t in topics)
        if names == self.names and self._seen is not None:
            self._change(cells, plain)
            if keep in names and keep != self.cursor_name:
                self.move_cursor(row=names.index(keep))
        else:
            self._draw(names, cells, keep or self.cursor_name)
        self._seen = plain

    def _change(self, cells, plain):
        """The cells whose text changed, in place."""
        for name, row, now, before in zip(self.names, cells, plain, self._seen, strict=True):
            for key, cell, text, old in zip(COLUMNS, row, now, before, strict=True):
                if text != old:
                    self.update_cell(name, key, cell)

    def _draw(self, names, cells, keep):
        """Every row again, for a new list of names: the cursor stays on its topic, the scroll
        where it was."""
        scroll = self.scroll_y
        self.names = names
        self.clear()
        for name, row in zip(names, cells, strict=True):
            self.add_row(*row, key=name)
        if names:
            self.move_cursor(row=names.index(keep) if keep in names else 0, scroll=False)
        self.call_after_refresh(self._scroll_back, scroll)

    def _scroll_back(self, scroll):
        """The scroll of before, then only as far as the cursor needs to show."""
        self.scroll_to(y=scroll, animate=False, immediate=True)
        if self.names:
            self.move_cursor(row=self.cursor_row)

    @property
    def cursor_name(self) -> str:
        if not self.names or self.cursor_row >= len(self.names):
            return ""
        return self.names[self.cursor_row]


class TopicFilterInput(Input):
    """The filter line: words of a name or a type. Esc clears it, Enter gives the keys back to
    the list. Ctrl+X stays stop all."""

    DEFAULT_CSS = """
    TopicFilterInput { height: 1; border: none; padding: 0 1; background: $boost; }
    TopicFilterInput:focus { border: none; }
    """
    BINDINGS = [
        Binding("escape", "clear_filter", "Clear", show=False),
        Binding("ctrl+x", "app.ask('stop')", "Stop all", show=False),
    ]

    def __init__(self, **kwargs):
        super().__init__(placeholder="/ filter: words of a topic or a type", compact=True, **kwargs)

    def action_clear_filter(self):
        self.value = ""
        self.screen.query_one("#t-table").focus()

    def on_input_submitted(self, event):
        event.stop()
        self.screen.query_one("#t-table").focus()
