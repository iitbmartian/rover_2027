"""Overview (F1): levels, the four wheels, the command, the battery and the events."""

import time

from rich.text import Text
from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Grid, Horizontal
from textual.widgets import DataTable, Static

from ..data.driving import DriveKeys
from ..data.hub import SETS
from ..data.snapshot import UP
from ..widgets.box import Box
from ..widgets.graph import BatteryPlots, TracePlot
from ..widgets.modals import Confirm
from ..widgets.words import (
    EVENT_STYLES,
    BatteryWords,
    CommandWords,
    LevelWords,
    WheelWords,
)
from .base import PanelScreen

WHEEL_KEY = Text.assemble(
    ("angle", "cyan"), "  ", ("speed", "green"), "  ", ("target", "white")
)  # the colours of a wheel's graph
WHEEL_NAMES = {"fl": "front left", "fr": "front right", "bl": "back left", "br": "back right"}
GRAPH_EVERY = 3  # updates between two redraws of a graph: they cost the most
SECONDS = 10  # of a wheel's graph
ASK = {
    "full": "Start the full set?\n\n"
    + SETS["full"]
    + ".\nThe rover may move once the brake is released.",
    "bench": "Start the bench set?\n\n"
    + SETS["bench"]
    + ".\nLift the wheels before the first run.",
    "stop": "Stop all?\n\n" + SETS["stop"] + ".",
}


class WheelBox(Box):
    """One wheel: angle and speed against their targets, and the last 10 seconds."""

    def __init__(self, name):
        super().__init__(f"{name} {WHEEL_NAMES[name]}", id=f"wheel-{name}")
        self.border_subtitle = WHEEL_KEY
        self.wheel = name
        self._words = None

    def compose(self) -> ComposeResult:
        yield Static(id=f"words-{self.wheel}")
        yield TracePlot(id=f"plot-{self.wheel}")

    def update_from(self, wheel, graph):
        words = WheelWords.lines(wheel)
        if words.plain != self._words:
            self._words = words.plain
            self.query_one(f"#words-{self.wheel}", Static).update(words)
        if graph:
            self.query_one(f"#plot-{self.wheel}", TracePlot).draw(
                [
                    (wheel.angle_target_trace, "white", "left"),
                    (wheel.angle_trace, "cyan", "left"),
                    (wheel.speed_target_trace, "white", "right"),
                    (wheel.speed_trace, "green", "right"),
                ],
                SECONDS,
                labels=False,
            )


class OverviewScreen(PanelScreen):
    """The first screen. Drive keys count only while a widget of this screen has the focus.

    Example:
        OverviewScreen(hub, clock=time.monotonic)
    """

    can_focus = False
    BINDINGS = [
        Binding("f,F", "ask('full')", "Full set"),
        Binding("b,B", "ask('bench')", "Bench set"),
        Binding("enter", "toggle_level", "Level up/down", show=True),
    ]
    DEFAULT_CSS = """
    OverviewScreen { layout: vertical; }
    #top { height: 3fr; }
    #bottom { height: 2fr; }
    #levels-box { width: 38; }
    #wheels { grid-size: 2 2; grid-gutter: 0; width: 1fr; height: 100%; }
    #command-box { width: 38; }
    #detail { height: 1; color: $text-muted; }
    #levels { height: 1fr; }
    DataTable { background: transparent; overflow-x: hidden; }
    #events { height: 1fr; text-wrap: nowrap; text-overflow: ellipsis; }
    """

    def __init__(self, hub, clock=time.monotonic, **kwargs):
        super().__init__(hub, **kwargs)
        self._keys = DriveKeys(hub.hold, clock)
        self._levels_seen = ()
        self._events_seen, self._room = (), 0
        self._levels = {}
        self._updates = 0

    def compose(self) -> ComposeResult:
        with Horizontal(id="top"):
            with Box("Levels", id="levels-box"):
                yield DataTable(id="levels", cursor_type="row", zebra_stripes=False)
                yield Static(id="detail")
            with Grid(id="wheels"):
                for name in WHEEL_NAMES:
                    yield WheelBox(name)
        with Horizontal(id="bottom"):
            with Box("Command", id="command-box"):
                yield Static(id="command")
            with Box("Battery", id="battery-box"):
                yield Static(id="charge")
                yield BatteryPlots(id="battery-plot")
            with Box("Events", id="events-box"):
                yield Static(id="events")

    def on_mount(self):
        table = self.query_one("#levels", DataTable)
        table.add_column("level", key="level", width=12)
        table.add_column("state", key="state", width=9)
        table.add_column("on", key="on")
        table.focus()
        self.set_interval(0.05, self._keys.tick)

    # -- what the app tells us -----------------------------------------------------------------
    def update_from(self, snap):
        self._updates += 1
        graphs = self._updates % GRAPH_EVERY == 1
        self._levels_table(snap.levels)
        self._events(snap.events)
        for box, wheel in zip(self.query(WheelBox), snap.wheels, strict=False):
            box.update_from(wheel, graphs)
        words = CommandWords.lines(snap.command)
        command = self.query_one("#command", Static)
        if words.plain != getattr(command, "seen", ""):
            command.seen = words.plain
            command.update(words)
        self._battery(snap.battery, graphs)

    def _battery(self, battery, graphs):
        width = self.query_one("#battery-box").size.width - 4
        self.query_one("#charge", Static).update(BatteryWords.lines(battery, width))
        self.query_one("#battery-plot", BatteryPlots).update_from(battery, graphs)

    def _levels_table(self, levels):
        table = self.query_one("#levels", DataTable)
        keys = tuple((v.name, v.computer, v.depth) for v in levels)
        if keys != self._levels_seen:
            row = table.cursor_row
            table.clear()
            for index, level in enumerate(levels):
                table.add_row(
                    LevelWords.name(level),
                    LevelWords.state(level),
                    LevelWords.computer(level),
                    key=str(index),
                )
            self._levels_seen = keys
            if levels:
                table.move_cursor(row=min(row, len(levels) - 1))
        else:
            for index, level in enumerate(levels):
                table.update_cell(str(index), "state", LevelWords.state(level))
        self._levels = dict(enumerate(levels))
        row = table.cursor_row
        detail = LevelWords.detail(levels[row]) if levels and row < len(levels) else ""
        self.query_one("#detail", Static).update(detail)

    def _events(self, events):
        """The newest events that fit the box, one line each, cut with an ellipsis."""
        box = self.query_one("#events", Static)
        room = max(1, box.size.height)
        shown = events[-room:]
        if shown == self._events_seen and room == self._room:
            return
        self._events_seen, self._room = shown, room
        text = Text(no_wrap=True, overflow="ellipsis")
        for number, event in enumerate(shown):
            text.append("\n" if number else "")
            text.append(event.when + " ", "dim")
            text.append(event.text, EVENT_STYLES.get(event.kind, ""))
        box.update(text)

    # -- keys ----------------------------------------------------------------------------------
    def on_key(self, event):
        if self.take_key(event):
            event.stop()

    def take_key(self, event) -> bool:
        """Drive keys, space, 1-4, + -, J. True when the key was one of them."""
        key, char = event.key.lower(), event.character or ""  # W drives as w does
        if key in ("w", "a", "s", "d"):
            self._keys.press(key)
        elif key == "space":
            self._keys.stop()
            self.hub.stop_driving()
        elif char in ("1", "2", "3", "4"):
            self.hub.choose_mode(int(char))
        elif char in ("+", "="):
            self.hub.change_scale(1)
        elif char in ("-", "_"):
            self.hub.change_scale(-1)
        elif key == "j":
            self._keys.stop()
            self.hub.toggle_joystick()
        else:
            return False
        return True

    def on_descendant_blur(self, event):
        """The focus left this screen: the rover stops."""
        if not self.has_focus_within:
            self._keys.stop()

    def on_leave(self):
        self._keys.stop()

    # -- actions -------------------------------------------------------------------------------
    def action_ask(self, name):
        def answer(yes):
            if yes:
                self.hub.run_set(name)

        self.app.push_screen(Confirm(ASK[name]), answer)

    def action_toggle_level(self):
        table = self.query_one("#levels", DataTable)
        level = self._levels.get(table.cursor_row)
        if level is None:
            return
        if level.state == UP:
            self.hub.level_down(level.name)
        else:
            self.hub.level_up(level.name)

    def on_data_table_row_selected(self, event):
        event.stop()
        self.action_toggle_level()

    def on_data_table_row_highlighted(self, event):
        level = self._levels.get(event.cursor_row)
        self.query_one("#detail", Static).update(LevelWords.detail(level) if level else "")
