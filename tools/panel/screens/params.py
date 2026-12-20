"""Params (F5): the tree of places on the left, the values of the chosen branch on the right, and
the buttons that apply, save, or apply and restart what was edited."""

import time

from rich.text import Text
from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal
from textual.widgets import Button, Static

from ..data.params_data import Edits, ParamsView, ParamTree, ParamWords, Worker
from ..widgets.box import Box
from ..widgets.modals import Confirm
from ..widgets.params_inputs import SearchInput, ValueInput
from ..widgets.params_tables import BranchTable, ValueTable
from ..widgets.params_words import ParamCells
from .base import PanelScreen

POLL = 4.0  # s between two reads of the rover's values
KEYS = {
    "slash": "search",
    "ctrl+s": "save",
    "ctrl+a": "apply",
    "ctrl+e": "restart",
    "ctrl+z": "revert",
    "c": "only_changed",
    "d": "only_differs",
}
WORKING = {"apply": "Applying", "save": "Saving", "restart": "Saving and restarting"}


class ParamsScreen(PanelScreen):
    """Places with search on the left, values on the right. Enter on a place folds it, Enter on a
    value edits it. Ctrl+A applies, Ctrl+S saves, Ctrl+E applies and restarts (asked first), Ctrl+Z
    reverts, / searches, C shows only the changed values, D those where the rover differs from the
    file. Capital and small letters do the same.

    Example:
        ParamsScreen(hub)
    """

    can_focus = False
    BINDINGS = [
        Binding("slash", "search", "Search"),
        Binding("ctrl+a", "apply", "Apply"),
        Binding("ctrl+s", "save", "Save"),
        Binding("ctrl+e", "restart", "Apply+restart"),
        Binding("ctrl+z", "revert", "Revert"),
        Binding("c,C", "only_changed", "Changed", show=False),
        Binding("d,D", "only_differs", "Differs", show=False),
        Binding("escape", "drop_edit", "Undo row", show=False),
    ]
    DEFAULT_CSS = """
    ParamsScreen { layout: horizontal; }
    #p-places { width: 28; }
    #p-bar { height: 1; }
    #p-bar SearchInput { width: 1fr; }
    #p-toggles { width: 30; height: 1; color: $text-muted; }
    #p-detail { height: 2; }
    #p-buttons { height: 1; }
    #p-buttons Button { margin-right: 1; min-width: 6; }
    #p-status { height: 1; }
    """

    def __init__(self, hub, **kwargs):
        super().__init__(hub, **kwargs)
        self._view, self._edits = ParamsView(), Edits()
        self._feed, self._act = Worker(), Worker()
        self._last = -POLL
        self._results, self._open = {}, set()
        self._path, self._words = "", ""
        self._changed = self._differs = False
        self._failure = self._summary = self._working = self._what = ""

    def compose(self) -> ComposeResult:
        with Horizontal():
            with Box("Places", id="p-places"):
                yield BranchTable(id="p-tree")
            with Box("Values", id="p-values"):
                with Horizontal(id="p-bar"):
                    yield SearchInput("search a name, node or meaning", id="p-search")
                    yield Static(id="p-toggles")
                yield ValueTable(id="p-table")
                yield Static(id="p-detail")
                yield ValueInput("Enter on a value edits it", id="p-value")
                yield Static(id="p-status")
                with Horizontal(id="p-buttons"):
                    yield Button("Apply ^A", id="apply", compact=True, variant="primary")
                    yield Button("Save ^S", id="save", compact=True, variant="primary")
                    yield Button(
                        "Apply and restart ^E", id="restart", compact=True, variant="warning"
                    )
                    yield Button("Revert ^Z", id="revert", compact=True)

    # -- what the app tells us -----------------------------------------------------------------
    def update_from(self, snap):
        self._read()
        self._finish()
        self._draw()

    def _read(self):
        done = self._feed.take()
        if done is not None:
            view, error = done
            if error:
                self._view = ParamsView(error)
            else:
                self._view = view
                self._edits.tidy(view.rows)
        if not self._feed.busy and time.monotonic() - self._last >= POLL:
            self._last = time.monotonic()
            self._feed.start(self.hub.params_view)

    def _finish(self):
        done = self._act.take()
        if done is None:
            return
        results, error = done
        what, self._working = self._what, ""
        if error:
            self._failure = error
            return
        self._failure = ""
        for result in results:
            self._results[result.id] = result
            if result.result != "refused" and what != "apply":
                self._edits.drop(result.id)
        self._summary = ParamWords.summary(results)
        self._last = -POLL  # read the values again at once

    # -- drawing -------------------------------------------------------------------------------
    @property
    def rows(self) -> tuple:
        return self._view.rows

    def _shown(self) -> list:
        return ParamTree.visible(
            self.rows, self._words, self._changed, self._differs, self._path, self._edits
        )

    def _draw(self):
        tree = self.query_one("#p-tree", BranchTable)
        lines = ParamTree.lines(self.rows, self._open, self._edits.ids)
        if not self._open and lines:
            self._open.add(lines[0].path)
            lines = ParamTree.lines(self.rows, self._open, self._edits.ids)
        if not self._path and lines:
            self._path = lines[0].path
        tree.show(lines, keep=self._path)
        self._draw_values()
        self._draw_bottom()

    def _cells(self, row):
        edit = self._edits.get(row.id)
        return ParamCells.row(row, edit, self._edits.conflict(row), self._results.get(row.id))

    def _draw_values(self):
        table = self.query_one("#p-table", ValueTable)
        shown = self._shown()
        table.show([(r.id, self._cells(r)) for r in shown], keep=table.cursor_id)
        searching = bool(self._words) or self._changed or self._differs
        box = self.query_one("#p-values", Box)
        box.border_title = f"{len(shown)} found" if searching else self._path.replace("/", " > ")
        row = self.selected_row
        first, second = ParamCells.detail(
            row,
            row and self._edits.get(row.id),
            bool(row) and self._edits.conflict(row),
            row and self._results.get(row.id),
        )
        self.query_one("#p-detail", Static).update(Text("\n").join([first, second]))
        mark = lambda on: "x" if on else " "  # noqa: E731
        self.query_one("#p-toggles", Static).update(
            f"[{mark(self._changed)}] c changed [{mark(self._differs)}] d differs"
        )

    def _draw_bottom(self):
        buttons = self._edits.buttons(self.rows)
        busy = bool(self._working)
        self.query_one("#apply", Button).disabled = busy or not buttons.live
        self.query_one("#save", Button).disabled = busy or not buttons.live
        self.query_one("#restart", Button).disabled = busy or not buttons.restart
        self.query_one("#revert", Button).disabled = busy or not buttons.revert
        count = len(self._edits)
        summary = self._summary or (f"{count} changed" if count else "Nothing changed")
        if count and buttons.restart:
            summary += ", needs a restart"
        self.query_one("#p-status", Static).update(
            ParamCells.status(
                self._working,
                self._failure,
                buttons.invalid,
                self._view.problem or self._view.waiting,
                summary,
            )
        )

    @property
    def selected_row(self):
        wanted = self.query_one("#p-table", ValueTable).cursor_id
        return next((r for r in self.rows if r.id == wanted), None)

    # -- the tree and the values ---------------------------------------------------------------
    def on_data_table_row_highlighted(self, event):
        table = event.control
        if table.drawing:
            return
        if isinstance(table, BranchTable) and table.cursor_path != self._path:
            self._path = table.cursor_path
            self._draw_values()
        elif isinstance(table, ValueTable):
            self._draw_values()

    def on_data_table_row_selected(self, event):
        event.stop()
        if isinstance(event.control, BranchTable):
            self._fold(event.control.cursor_path)
        else:
            self._begin_edit()

    def _fold(self, path):
        self._path = path
        lines = self.query_one("#p-tree", BranchTable).lines
        if any(line.path == path and line.foldable for line in lines):
            self._open.symmetric_difference_update({path})
        self._draw()

    def _begin_edit(self):
        row = self.selected_row
        if row is None:
            return
        edit = self._edits.get(row.id)
        if isinstance(row.value, bool):
            now = (edit.text == "true") if edit else row.value
            self._edits.set(row, "false" if now else "true")
            self._results.pop(row.id, None)
            return self._draw()
        box = self.query_one("#p-value", ValueInput)
        box.value = edit.text if edit else ParamWords.show(row.value)
        box.focus()

    def on_input_submitted(self, event):
        event.stop()
        if event.input.id == "p-search":
            return self.query_one("#p-table").focus()
        row = self.selected_row
        if row is not None:
            self._edits.set(row, event.value)
            self._results.pop(row.id, None)
        self.query_one("#p-value", ValueInput).value = ""
        self.query_one("#p-table").focus()
        self._draw()

    def on_input_changed(self, event):
        event.stop()
        if event.input.id == "p-search":
            self._words = event.value
            self._draw_values()

    def on_button_pressed(self, event):
        event.stop()
        getattr(self, f"action_{event.button.id}")()
        self.query_one("#p-table").focus()

    # -- keys ----------------------------------------------------------------------------------
    def take_key(self, event) -> bool:
        """The keys of this screen while the focus is on the tab bar or elsewhere."""
        if self.app.screen is not self.screen or self.has_focus_within:
            return False
        action = KEYS.get(event.key.lower())
        if action is None:
            return False
        getattr(self, f"action_{action}")()
        return True

    def action_search(self):
        self.query_one("#p-search").focus()

    def action_leave_input(self, box=None):
        """Esc in a line: the value is not kept, the search is cleared."""
        box = box or self.app.focused
        if isinstance(box, SearchInput):
            box.value = ""
            self._words = ""
        self.query_one("#p-table").focus()
        self._draw()

    def action_only_changed(self):
        self._changed = not self._changed
        self._draw()

    def action_only_differs(self):
        self._differs = not self._differs
        self._draw()

    def action_drop_edit(self):
        row = self.selected_row
        if row is not None:
            self._edits.drop(row.id)
            self._results.pop(row.id, None)
            self._draw()

    def action_revert(self):
        if self._working or not self._edits.ids:
            return
        self._edits.clear()
        self._results.clear()
        self._failure = self._summary = ""
        self._draw()

    def action_apply(self):
        self._send("apply", self.hub.params_apply, live=True)

    def action_save(self):
        self._send("save", self.hub.params_save, live=True)

    def action_restart(self):
        if self._working or not self._edits.buttons(self.rows).restart:
            return
        edited = [r for r in self.rows if self._edits.get(r.id)]

        def answer(yes):
            if yes:
                self._send("restart", self.hub.params_restart, live=False)

        self.app.push_screen(Confirm(ParamWords.restart(edited)), answer)

    def _send(self, what, call, live):
        """Start a button's work in a thread, when the edits allow that button."""
        buttons = self._edits.buttons(self.rows)
        if self._working or not (buttons.live if live else buttons.restart):
            return
        changes = self._edits.changes(self.rows)
        if self._act.start(lambda: call(changes)):
            self._working, self._what = WORKING[what], what
            self._summary = self._failure = ""
            self._results.clear()
            self._draw_bottom()
