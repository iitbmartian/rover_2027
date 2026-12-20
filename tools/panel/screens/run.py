"""Run (F2): the processes with their nodes, and the live log of the selected process."""

from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal
from textual.widgets import Static

from ..data.run_data import LogLines, LogPlace, LogTail, RunTree
from ..widgets.box import Box
from ..widgets.modals import Confirm
from ..widgets.run_log import FilterInput, LogView
from ..widgets.run_tree import RunTable
from ..widgets.run_words import RunWords
from ..widgets.still import StillText
from .base import PanelScreen
from .overview import ASK as SET_ASK

ASK = {
    "down": "Stop {name}?\n\n{name} goes down, and what only ran for it. Those above it keep "
    "running and say so.",
    "restart": "Restart {name}?\n\n{name} stops and starts again.",
}
KEYS = {
    "u": "process_up",
    "d": "process_down",
    "e": "process_restart",
    "l": "toggle_follow",
    "slash": "filter",
    "enter": "fold",
    "f": "full_set",
    "b": "bench_set",
}
LOOK_AGAIN = 10  # updates between two looks for a log that is not there yet


class RunScreen(PanelScreen):
    """Processes as a tree with their nodes on the left, the log of the selected one on the right.
    U up, D down, E restart (D and E ask first), Enter folds the nodes, L follows the log,
    / filters.
    Capital and small letters do the same.

    Example:
        RunScreen(hub)
    """

    can_focus = False
    BINDINGS = [
        Binding("u,U", "process_up", "Up"),
        Binding("d,D", "process_down", "Down"),
        Binding("e,E", "process_restart", "Restart"),
        Binding("l,L", "toggle_follow", "Follow"),
        Binding("slash", "filter", "Filter"),
        Binding("enter", "fold", "Nodes"),
        Binding("f,F", "full_set", "Full set", show=False),
        Binding("b,B", "bench_set", "Bench set", show=False),
    ]
    DEFAULT_CSS = """
    RunScreen { layout: horizontal; }
    #run-processes { width: 54; }
    #run-detail { height: 1; color: $text-muted; text-wrap: nowrap; text-overflow: ellipsis; }
    #run-status { height: 1; }
    #run-note { height: 1fr; color: $text-muted; padding: 1 0; }
    """

    def __init__(self, hub, **kwargs):
        super().__init__(hub, **kwargs)
        self._tree, self._tail, self._lines = RunTree(), LogTail(), LogLines()
        self._processes, self._this = (), ""
        self._selected = ""  # the key of the selected process
        self._following = True
        self._opened = None  # the (key, path) of the log shown
        self._updates = 0

    def compose(self) -> ComposeResult:
        with Horizontal():
            with Box("Processes", id="run-processes"):
                yield RunTable(id="run-tree")
                yield StillText(id="run-detail")
            with Box("Log", id="run-log"):
                yield StillText(id="run-status")
                yield LogView(id="run-lines")
                yield StillText(id="run-note")
                yield FilterInput(id="run-filter")

    def on_mount(self):
        self.query_one("#run-filter").display = False
        self.query_one("#run-note").display = False

    # -- what the app tells us -----------------------------------------------------------------
    def update_from(self, snap):
        self._updates += 1
        self._processes, self._this = snap.processes, snap.computer
        keys = [self._tree.process_key(process) for process in snap.processes]
        if self._selected not in keys:
            self._selected = keys[0] if keys else ""
        self._draw_tree()
        self._log()

    def _draw_tree(self, keep=""):
        table = self.query_one("#run-tree", RunTable)
        rows = self._tree.rows(self._processes, self._selected)
        table.show(rows, keep or table.cursor_key or "")
        process = self.selected_process
        self.query_one("#run-detail", Static).update(RunWords.detail(process))

    @property
    def selected_process(self):
        for process in self._processes:
            if self._tree.process_key(process) == self._selected:
                return process
        return None

    def on_data_table_row_highlighted(self, event):
        """The cursor is on a process or on one of its nodes: that process is the selected one."""
        table = self.query_one("#run-tree", RunTable)
        if table.drawing or event.row_key.value != table.cursor_key:
            return  # a cursor move that drawing the table made, and already out of date
        row = table.tree_rows[table.cursor_row]
        if row.process_key != self._selected:
            self._selected = row.process_key
            self._draw_tree(keep=row.key)
            self._log()

    def on_data_table_row_selected(self, event):
        event.stop()
        self.action_fold()

    # -- the log -------------------------------------------------------------------------------
    def _log(self):
        process = self.selected_process
        view = self.query_one("#run-lines", LogView)
        note = self.query_one("#run-note", Static)
        box = self.query_one("#run-log", Box)
        box.border_title = f"Log: {process.name}" if process else "Log"
        if process is None:
            return self._show_note(view, note, "no processes")
        if LogPlace.elsewhere(process, self._this):
            return self._show_note(view, note, LogPlace.note(process))
        key = self._tree.process_key(process)
        if self._opened is None or self._opened[0] != key or self._updates % LOOK_AGAIN == 0:
            self._open(key, self.hub.log_path(process.name))
        if self._opened[1] is None:
            return self._show_note(view, note, f"no log of {process.name} on this computer yet")
        view.display, note.display = True, False
        change = self._tail.poll()
        if change.reset:
            self._lines.apply(change)
            view.replace(self._lines.shown())
        elif change.lines:
            view.add(self._lines.apply(change))
        self._status()

    def _open(self, key, path):
        if self._opened == (key, path):
            return
        self._opened = (key, path)
        self._tail.open(path)
        self._lines = LogLines()
        self._lines.set_filter(self.query_one("#run-filter", FilterInput).value)
        self.query_one("#run-lines", LogView).replace([])

    def _show_note(self, view, note, words):
        self._opened = None
        self._tail.open(None)
        view.display, note.display = False, True
        note.update(words)
        self.query_one("#run-status", Static).update("")

    def _status(self):
        self.query_one("#run-status", Static).update(
            RunWords.status(
                self._following, self._lines.text, len(self._lines.shown()), self._lines.total
            )
        )

    def on_input_changed(self, event):
        event.stop()
        self._lines.set_filter(event.value)
        self.query_one("#run-lines", LogView).replace(self._lines.shown())
        self._status()

    # -- keys ----------------------------------------------------------------------------------
    def take_key(self, event) -> bool:
        """The keys of this screen while the focus is on the tab bar or elsewhere."""
        if self.app.screen is not self.screen:  # a question stands over the screen
            return False
        if self.has_focus_within:  # the bindings of this screen took the key already
            return False
        action = KEYS.get(event.key.lower())
        if action is None:
            return False
        getattr(self, f"action_{action}")()
        return True

    def action_process_up(self):
        process = self.selected_process
        if process:
            self.hub.process_up(process.name)

    def action_process_down(self):
        self._ask("down", self.hub.process_down)

    def action_process_restart(self):
        self._ask("restart", self.hub.process_restart)

    def _ask(self, kind, act):
        process = self.selected_process
        if process is None:
            return

        def answer(yes):
            if yes:
                act(process.name)

        self.app.push_screen(Confirm(ASK[kind].format(name=process.name)), answer)

    def action_full_set(self):
        self._ask_set("full")

    def action_bench_set(self):
        self._ask_set("bench")

    def _ask_set(self, name):
        def answer(yes):
            if yes:
                self.hub.run_set(name)

        self.app.push_screen(Confirm(SET_ASK[name]), answer)

    def action_toggle_follow(self):
        self._following = not self._following
        self.query_one("#run-lines", LogView).follow(self._following)
        self._status()

    def action_filter(self):
        box = self.query_one("#run-filter", FilterInput)
        box.display = True
        box.focus()

    def action_fold(self):
        if self._selected:
            self._tree.flip(self._selected)
            self._draw_tree(keep=f"L|{self._selected}")
