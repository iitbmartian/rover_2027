"""Overview (F1): processes, the four wheels, the arm, the command, the battery and the events."""

import time

from rich.text import Text
from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Grid, Horizontal
from textual.widgets import DataTable, Static

from ..data.arm_readings import BOARDS as ARM
from ..data.driving import DriveKeys
from ..data.hub import SETS
from ..data.snapshot import UP
from ..widgets.box import Box
from ..widgets.graph import BatteryPlots, TracePlot
from ..widgets.modals import Confirm
from ..widgets.still import StillText
from ..widgets.words import (
    ArmWords,
    BatteryWords,
    CommandWords,
    EventWords,
    ProcessWords,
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

    def update_from(self, wheel, graph, trouble=""):
        """trouble: why the wheel has no data, shown in the title while it has none."""
        title = f"{self.wheel} {WHEEL_NAMES[self.wheel]}"
        self.border_title = title if wheel.fresh or not trouble else f"{title}: {trouble}"
        self.set_class(not wheel.fresh and bool(trouble), "-trouble")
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


class ArmBox(Box):
    """One board of the arm: what it reports and the last 10 seconds. Two motors: the encoder of
    each. One motor: its encoder and its current. An axis: the speed the arm controls ask for."""

    KEYS = {
        0: Text("asked speed", "cyan"),
        1: Text.assemble(("encoder", "cyan"), " ", ("amps", "green")),
        2: Text.assemble(("M1", "cyan"), " ", ("M2", "green"), " encoder"),
    }

    def __init__(self, name):
        super().__init__(name, id=f"arm-{name}")
        self.board = name
        self._words = None

    def compose(self) -> ComposeResult:
        yield Static(id=f"arm-words-{self.board}")
        yield TracePlot(id=f"arm-plot-{self.board}")

    def update_from(self, arm, graph):
        self.border_subtitle = self.KEYS[len(arm.motors)]
        words = ArmWords.lines(arm, self.content_size.width)
        if words != self._words:
            self._words = words
            self.query_one(f"#arm-words-{self.board}", Static).update(words)
        if graph:
            self.query_one(f"#arm-plot-{self.board}", TracePlot).draw(
                self._traces(arm), SECONDS, labels=False
            )

    @staticmethod
    def _traces(arm) -> list:
        if not arm.motors:
            return [(arm.asked_trace, "cyan", "left")]
        first = arm.motors[0]
        second = arm.motors[1].place_trace if len(arm.motors) > 1 else first.amps_trace
        return [(first.place_trace, "cyan", "left"), (second, "green", "right")]


class OverviewScreen(PanelScreen):
    """The first screen. Drive keys count only while a widget of this screen has the focus.

    Example:
        OverviewScreen(hub, clock=time.monotonic)
    """

    can_focus = False
    BINDINGS = [
        Binding("f,F", "ask('full')", "Full set"),
        Binding("b,B", "ask('bench')", "Bench set"),
        Binding("enter", "toggle_process", "Process up/down", show=True),
    ]
    DEFAULT_CSS = """
    OverviewScreen { layout: vertical; }
    #top { height: 12fr; }
    #arm { height: 6fr; }
    #arm Static, #wheels Static { text-wrap: nowrap; }
    #arm TracePlot, #wheels TracePlot { min-height: 2; }
    #battery-box TracePlot { min-height: 1; }
    #bottom { height: 8fr; }
    #processes-box { width: 38; }
    #wheels { grid-size: 2 2; grid-gutter: 0; width: 1fr; height: 100%; }
    #command-box { width: 38; }
    #detail { height: 1; color: $text-muted; }
    #processes { height: 1fr; }
    WheelBox.-trouble { border-title-color: $error; }
    DataTable { background: transparent; overflow-x: hidden; }
    #events { height: 1fr; text-wrap: nowrap; text-overflow: ellipsis; }
    """

    def __init__(self, hub, clock=time.monotonic, **kwargs):
        super().__init__(hub, **kwargs)
        self._keys = DriveKeys(hub.hold, clock)
        self._processes_seen = ()
        self._events_seen, self._room = (), 0
        self._processes = {}
        self._updates = 0

    def compose(self) -> ComposeResult:
        with Horizontal(id="top"):
            with Box("Processes", id="processes-box"):
                yield DataTable(id="processes", cursor_type="row", zebra_stripes=False)
                yield StillText(id="detail")
            with Grid(id="wheels"):
                for name in WHEEL_NAMES:
                    yield WheelBox(name)
        with Horizontal(id="arm"):
            for name in ARM:
                yield ArmBox(name)
        with Horizontal(id="bottom"):
            with Box("Command", id="command-box"):
                yield Static(id="command")
            with Box("Battery", id="battery-box"):
                yield StillText(id="charge")
                yield BatteryPlots(id="battery-plot")
            with Box("Events (^L all)", id="events-box"):
                yield Static(id="events")

    def on_mount(self):
        table = self.query_one("#processes", DataTable)
        table.add_column("process", key="process", width=12)
        table.add_column("state", key="state", width=9)
        table.add_column("on", key="on")
        table.focus()
        self.set_interval(0.05, self._keys.tick)

    # -- what the app tells us -----------------------------------------------------------------
    def update_from(self, snap):
        self._updates += 1
        graphs = self._updates % GRAPH_EVERY == 1
        self._processes_table(snap.processes)
        self._events(snap.events)
        for box, wheel in zip(self.query(WheelBox), snap.wheels, strict=False):
            box.update_from(wheel, graphs, snap.hardware.joints.trouble(box.wheel))
        for box, arm in zip(self.query(ArmBox), snap.arm, strict=False):
            box.update_from(arm, graphs)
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

    def _processes_table(self, processes):
        table = self.query_one("#processes", DataTable)
        keys = tuple((v.name, v.computer, v.depth) for v in processes)
        if keys != self._processes_seen:
            row = table.cursor_row
            table.clear()
            for index, process in enumerate(processes):
                table.add_row(
                    ProcessWords.name(process),
                    ProcessWords.state(process),
                    ProcessWords.computer(process),
                    key=str(index),
                )
            self._processes_seen = keys
            if processes:
                table.move_cursor(row=min(row, len(processes) - 1))
        else:
            for index, process in enumerate(processes):
                if process.state != self._processes[index].state:
                    table.update_cell(str(index), "state", ProcessWords.state(process))
        self._processes = dict(enumerate(processes))
        row = table.cursor_row
        detail = ProcessWords.detail(processes[row]) if processes and row < len(processes) else ""
        self.query_one("#detail", Static).update(detail)

    def _events(self, events):
        """The newest events that fit the box, one line each, cut with an ellipsis."""
        box = self.query_one("#events", Static)
        room = max(1, box.size.height)
        shown = events[-room:]
        if shown == self._events_seen and room == self._room:
            return
        self._events_seen, self._room = shown, room
        box.update(EventWords.lines(shown))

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

    def leave_screen(self):
        self._keys.stop()

    # -- actions -------------------------------------------------------------------------------
    def action_ask(self, name):
        def answer(yes):
            if yes:
                self.hub.run_set(name)

        self.app.push_screen(Confirm(ASK[name]), answer)

    def action_toggle_process(self):
        table = self.query_one("#processes", DataTable)
        process = self._processes.get(table.cursor_row)
        if process is None:
            return
        if process.state == UP:
            self.hub.process_down(process.name)
        else:
            self.hub.process_up(process.name)

    def on_data_table_row_selected(self, event):
        event.stop()
        self.action_toggle_process()

    def on_data_table_row_highlighted(self, event):
        process = self._processes.get(event.cursor_row)
        self.query_one("#detail", Static).update(ProcessWords.detail(process) if process else "")
