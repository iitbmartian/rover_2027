"""The boards as a table; the cursor is the selected board."""

from textual.widgets import DataTable

from .hardware_words import COLUMNS, BoardWords


def fit(text, width):
    """A cell cut to the column, with a space after it: the table has no padding."""
    text.truncate(width - 1, overflow="ellipsis", pad=True)
    text.append(" ")
    return text


class BoardTable(DataTable):
    """One row per board. show() draws again and keeps the cursor on its board.

    Example:
        table.show(hardware.boards)
        table.selected  # "fl"
    """

    DEFAULT_CSS = """
    BoardTable { background: transparent; height: 1fr; overflow-x: hidden; scrollbar-size: 0 0; }
    """

    def __init__(self, **kwargs):
        super().__init__(cursor_type="row", zebra_stripes=False, cell_padding=0, **kwargs)
        self.rows_now = ()
        self._seen = None

    def on_mount(self):
        for name, width in COLUMNS:
            self.add_column(name, width=width, key=name)
        self.add_column("sensors", key="sensors")

    def show(self, boards):
        cells = [tuple(c.plain + str(c.style) for c in BoardWords.cells(b)) for b in boards]
        if cells == self._seen and len(boards) == len(self.rows_now):
            self.rows_now = tuple(boards)
            return
        keep = self.selected
        self._seen, self.rows_now = cells, tuple(boards)
        self.clear()
        for board in boards:
            self.add_row(*self._cells(board), key=board.name)
        names = [b.name for b in boards]
        if names:
            self.move_cursor(row=names.index(keep) if keep in names else 0)

    @staticmethod
    def _cells(board) -> tuple:
        cells = BoardWords.cells(board)
        widths = [width for _, width in COLUMNS]
        return (*(fit(c, w) for c, w in zip(cells, widths, strict=False)), cells[-1])

    @property
    def selected(self) -> str:
        """The name of the board under the cursor, "" when there are none."""
        if not self.rows_now or self.cursor_row >= len(self.rows_now):
            return ""
        return self.rows_now[self.cursor_row].name
