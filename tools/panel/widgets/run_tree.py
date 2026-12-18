"""The processes with their nodes, as a table whose rows are the tree."""

from textual.widgets import DataTable

from .run_words import RunWords


class RunTable(DataTable):
    """One row per process and, under the selected one, one per node. `tree_rows` are the TreeRow
    now drawn; show() draws again and keeps the cursor on the row it was on.

    Example:
        table.show(tree.rows(processes, selected), keep="L|boards@pi")
    """

    DEFAULT_CSS = """
    RunTable { background: transparent; height: 1fr; overflow-x: hidden; }
    """

    def __init__(self, **kwargs):
        super().__init__(cursor_type="row", zebra_stripes=False, **kwargs)
        self.tree_rows = ()
        self._seen = None
        self.drawing = (
            False  # True while show() fills the table: its cursor moves are not the user's
        )

    def on_mount(self):
        self.add_column("process", width=22)
        self.add_column("state", width=9)
        self.add_column("on", width=7)
        self.add_column("up")

    def show(self, rows, keep=""):
        cells = [(r.key, *map(str, RunWords.cells(r))) for r in rows]
        if rows == self.tree_rows and cells == self._seen:
            return
        self.tree_rows, self._seen = tuple(rows), cells
        self.drawing = True
        try:
            self.clear()
            for row in rows:
                self.add_row(*RunWords.cells(row), key=row.key)
            keys = [r.key for r in rows]
            if keys:
                self.move_cursor(row=keys.index(keep) if keep in keys else 0)
        finally:
            self.drawing = False

    @property
    def cursor_key(self) -> str:
        if not self.tree_rows or self.cursor_row >= len(self.tree_rows):
            return ""
        return self.tree_rows[self.cursor_row].key
