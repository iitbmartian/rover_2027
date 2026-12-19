"""The two tables of the Params screen: the branches and the values."""

from textual.widgets import DataTable

from .params_words import ParamCells


class BranchTable(DataTable):
    """One line per branch that is shown. `lines` are the BranchLine now drawn.

    Example:
        table.show(ParamTree.lines(rows, open_paths, edited), keep="Drive/Limits")
    """

    DEFAULT_CSS = "BranchTable { background: transparent; height: 1fr; overflow-x: hidden; }"

    def __init__(self, **kwargs):
        super().__init__(cursor_type="row", show_header=False, zebra_stripes=False, **kwargs)
        self.lines, self._seen, self.drawing = (), None, False

    def on_mount(self):
        self.add_column("branch")

    def show(self, lines, keep=""):
        cells = [ParamCells.branch(line).plain for line in lines]
        if cells == self._seen and tuple(lines) == self.lines:
            return
        self._seen, self.lines, self.drawing = cells, tuple(lines), True
        try:
            self.clear()
            for line in lines:
                self.add_row(ParamCells.branch(line), key=line.path)
            keys = [line.path for line in lines]
            if keys:
                self.move_cursor(row=keys.index(keep) if keep in keys else 0)
        finally:
            self.drawing = False

    @property
    def cursor_path(self) -> str:
        if not self.lines or self.cursor_row >= len(self.lines):
            return ""
        return self.lines[self.cursor_row].path


class ValueTable(DataTable):
    """One line per value: name, value (edited ones marked), on the rover, in the file, kind.
    `ids` are the row ids now drawn, in order.

    Example:
        table.show(rows_with_cells, keep="a.yaml||kp")
    """

    DEFAULT_CSS = "ValueTable { background: transparent; height: 1fr; }"

    def __init__(self, **kwargs):
        super().__init__(cursor_type="row", zebra_stripes=False, **kwargs)
        self.ids, self._seen, self.drawing = (), None, False

    def on_mount(self):
        self.add_column("name", width=22)
        self.add_column("value", width=10)
        self.add_column("rover", width=8)
        self.add_column("file", width=8)
        self.add_column("kind", width=7)

    def show(self, drawn, keep=""):
        """drawn: [(row_id, cells)]."""
        ids = tuple(i for i, _ in drawn)
        cells = [tuple(c.plain for c in cs) for _, cs in drawn]
        if ids == self.ids and cells == self._seen:
            return
        self.ids, self._seen, self.drawing = ids, cells, True
        try:
            self.clear()
            for row_id, row_cells in drawn:
                self.add_row(*row_cells, key=row_id)
            if ids:
                self.move_cursor(row=ids.index(keep) if keep in ids else 0)
        finally:
            self.drawing = False

    @property
    def cursor_id(self) -> str:
        if not self.ids or self.cursor_row >= len(self.ids):
            return ""
        return self.ids[self.cursor_row]
