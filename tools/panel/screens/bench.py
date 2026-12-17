"""Bench (F3): one wheel by hand, duty or angle and speed, with its readings and its graph."""

from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, Vertical
from textual.widgets import Button, Input, Label, Static

from ..data.bench_data import DUTY, LOOPS, WHEELS, BenchControl
from ..data.snapshot import UP
from ..widgets.bench_inputs import Field
from ..widgets.bench_words import BenchWords
from ..widgets.box import Box
from ..widgets.graph import TracePlot
from .base import PanelScreen

GRAPH_EVERY = 3  # updates between two redraws of the graph: it costs the most
SECONDS = 10  # of the graph
# keys of this screen that start or stop something: the focus must not be in a box
KEYS = {
    "w": "wheel",
    "m": "mode",
    "d": "drive",
    "s": "steer",
    "g": "both",
    "p": "stop_wheel",
    "u": "loops_up",
}
BUTTONS = {
    "b-drive": "drive",
    "b-steer": "steer",
    "b-both": "both",
    "b-stop-duty": "stop_wheel",
    "b-send": "send",
    "b-stop-loops": "stop_wheel",
    "bench-stop-all": "stop_all",
    "bench-mode-duty": "duty_mode",
    "bench-mode-loops": "loops_mode",
}


class BenchScreen(PanelScreen):
    """The Bench screen. Polling the hub at the refresh rate is what keeps the wheels running:
    BenchSession stops them a second after the polls stop. Leaving the screen shuts the bench.

    Space and Escape stop every wheel, also with the cursor in a box. Capital and small letters
    do the same.

    Example:
        BenchScreen(hub)
    """

    can_focus = False
    BINDINGS = [
        Binding("space", "stop_all", "STOP", priority=True),
        Binding("escape", "stop_all", "Stop all", show=False, priority=True),
        Binding("w,W", "key('w')", "Wheel", show=False),
        Binding("m,M", "key('m')", "Mode", show=False),
        Binding("d,D", "key('d')", "Drive", show=False),
        Binding("s,S", "key('s')", "Steer", show=False),
        Binding("g,G", "key('g')", "Both", show=False),
        Binding("p,P", "key('p')", "Stop wheel", show=False),
        Binding("u,U", "key('u')", "Loops"),
    ]
    DEFAULT_CSS = """
    BenchScreen { layout: vertical; }
    #bench-choose { height: 3; }
    #bench-choose Label { margin: 0 1 0 0; }
    #bench-choose Button { margin: 0 1 0 0; width: 8; min-width: 8; }
    #bench-choose #bench-mode-duty { width: 8; }
    #bench-choose #bench-mode-loops { width: 17; }
    #bench-choose #bench-gap { width: 1fr; }
    #bench-main { height: 1fr; }
    #bench-left { width: 42; }
    #bench-duty-box, #bench-loops-box { height: auto; }
    .buttons { height: 1; margin-top: 1; }
    .buttons Button { margin: 0 1 0 0; min-width: 7; }
    .hint { height: 3; color: $text-muted; }
    #bench-readings-box { width: 1fr; }
    #bench-plot-box { height: 1fr; min-height: 6; }
    #bench-bottom { height: 3; }
    #bench-stop-all { width: 24; height: 3; }
    #bench-reason { width: 1fr; height: 3; padding: 1 1 0 1; }
    """

    def __init__(self, hub, **kwargs):
        super().__init__(hub, **kwargs)
        self.control = BenchControl(hub)
        self._message = ""
        self._updates = 0
        self._loops_up = False
        self._labels = {}

    def compose(self) -> ComposeResult:
        with Box("Wheel (W) and mode (M)", id="bench-choose"), Horizontal():
            yield Label("wheel")
            for name in WHEELS:
                yield Button(name, id=f"bench-wheel-{name}", compact=True)
            yield Static(id="bench-gap")
            yield Label("mode")
            yield Button("Duty", id="bench-mode-duty", compact=True)
            yield Button("Angle and speed", id="bench-mode-loops", compact=True)
        with Horizontal(id="bench-main"):
            with Vertical(id="bench-left"):
                with Box("Duty", id="bench-duty-box"):
                    yield Field("drive", "0.20", "f-drive")
                    yield Field("steer", "0.20", "f-steer")
                    yield Field("seconds", "2", "f-secs")
                    with Horizontal(classes="buttons"):
                        yield Button("Drive", id="b-drive", compact=True)
                        yield Button("Steer", id="b-steer", compact=True)
                        yield Button("Both", id="b-both", compact=True)
                        yield Button("Stop", id="b-stop-duty", compact=True, variant="error")
                    yield Static(id="bench-hint-duty", classes="hint")
                with Box("Angle and speed", id="bench-loops-box"):
                    yield Field("angle deg", "0", "f-theta")
                    yield Field("speed rad/s", "0.0", "f-omega")
                    with Horizontal(classes="buttons"):
                        yield Button("Send", id="b-send", compact=True)
                        yield Button("Stop", id="b-stop-loops", compact=True, variant="error")
                    yield Static(id="bench-hint-loops", classes="hint")
                with Box("Graph", id="bench-plot-box"):
                    yield TracePlot(id="bench-plot")
            with Box("Readings", id="bench-readings-box"):
                yield Static(id="bench-readings")
        with Horizontal(id="bench-bottom"):
            yield Button("STOP ALL (Space)", id="bench-stop-all", variant="error")
            yield Static(id="bench-reason")

    def on_mount(self):
        self.query_one("#bench-loops-box").display = False
        self._paint_choice()

    # -- what the app tells us -----------------------------------------------------------------
    def update_from(self, snap):
        self._updates += 1
        view = self.control.poll()
        wheel = view.wheel(self.control.wheel)
        loops_up = any(level.name == "loops" and level.state == UP for level in snap.levels)
        self.query_one("#bench-readings", Static).update(BenchWords.readings(wheel))
        self._loops_up = loops_up
        self._show_reason()
        self.query_one("#bench-hint-duty", Static).update(BenchWords.limits(view))
        self.query_one("#bench-hint-loops", Static).update(self._hint(view, loops_up))
        self._wheel_labels(view)
        self._boxes()
        if self._updates % GRAPH_EVERY == 1:
            self._graph(snap)

    def _show_reason(self):
        text = BenchWords.reason(self._message, self.control.view, self._loops_up)
        self.query_one("#bench-reason", Static).update(text)

    @staticmethod
    def _hint(view, loops_up) -> str:
        if view.problem:
            return ""
        keys = "keys: G send, P stop" + ("" if loops_up else ", U loops up")
        return f"{BenchWords.limits(view)}\n{keys}"

    def _boxes(self):
        duty = self.control.mode == DUTY
        self.query_one("#bench-duty-box").display = duty
        self.query_one("#bench-loops-box").display = not duty

    def _wheel_labels(self, view):
        """A dot after the name of every wheel that runs."""
        for name in WHEELS:
            wheel = view.wheel(name)
            label = f"{name} ●" if wheel is not None and wheel.active else name
            if self._labels.get(name) != label:
                self._labels[name] = label
                self.query_one(f"#bench-wheel-{name}", Button).label = label

    def _paint_choice(self):
        for name in WHEELS:
            chosen = name == self.control.wheel
            self.query_one(f"#bench-wheel-{name}", Button).variant = (
                "primary" if chosen else "default"
            )
        for mode, button in ((DUTY, "bench-mode-duty"), (LOOPS, "bench-mode-loops")):
            chosen = mode == self.control.mode
            self.query_one(f"#{button}", Button).variant = "primary" if chosen else "default"
        self.query_one(
            "#bench-plot-box"
        ).border_title = f"{self.control.wheel}: angle cyan, speed green"

    def _graph(self, snap):
        wheel = next((w for w in snap.wheels if w.name == self.control.wheel), None)
        if wheel is None:
            return
        self.query_one("#bench-plot", TracePlot).draw(
            [
                (wheel.angle_target_trace, "white", "left"),
                (wheel.angle_trace, "cyan", "left"),
                (wheel.speed_target_trace, "white", "right"),
                (wheel.speed_trace, "green", "right"),
            ],
            SECONDS,
        )

    # -- keys ----------------------------------------------------------------------------------
    def take_key(self, event) -> bool:
        """Space and Escape stop every wheel, wherever the focus is; the letters of KEYS when the
        cursor is not in a box. True when the key was one of them."""
        key = event.key.lower()
        if key not in KEYS and key not in ("space", "escape"):
            return False
        if not self.has_focus_within:  # inside, the bindings above already did it
            self.action_stop_all() if key in ("space", "escape") else self.action_key(key)
        return True

    def action_key(self, key):
        if isinstance(self.app.focused, Input):  # typing a number: letters are not commands
            return
        self._act(KEYS[key])

    def on_button_pressed(self, event):
        event.stop()
        name = event.button.id or ""
        if name.startswith("bench-wheel-"):
            self.control.wheel = name.removeprefix("bench-wheel-")
            self._paint_choice()
        else:
            self._act(BUTTONS[name])

    def action_stop_all(self):
        self._act("stop_all")

    def _act(self, name):
        """One thing the person asked for. A refusal shows its reason; anything else clears it."""
        method = getattr(self, f"_do_{name}")
        self._message = method() or ""
        self._show_reason()

    def _do_wheel(self):
        self.control.next_wheel()
        self._paint_choice()

    def _do_mode(self):
        self._set_mode(LOOPS if self.control.mode == DUTY else DUTY)

    def _do_duty_mode(self):
        self._set_mode(DUTY)

    def _do_loops_mode(self):
        self._set_mode(LOOPS)

    def _set_mode(self, mode):
        self.control.mode = mode
        self._paint_choice()  # the next update shows the mode's own box

    def _do_loops_up(self):
        self.hub.level_up("loops")

    def _value(self, field):
        return self.query_one(f"#{field}", Input).value

    def _do_drive(self):
        return self._duty("drive")

    def _do_steer(self):
        return self._duty("steer")

    def _do_both(self):
        return self._do_send() if self.control.mode == LOOPS else self._duty("both")

    def _duty(self, what):
        if self.control.mode != DUTY:
            return "Duty is not the mode now"
        return self.control.duty(
            what, self._value("f-drive"), self._value("f-steer"), self._value("f-secs")
        )

    def _do_send(self):
        if self.control.mode != LOOPS:
            return "Angle and speed is not the mode now"
        return self.control.setpoint("both", self._value("f-theta"), self._value("f-omega"))

    def _do_stop_wheel(self):
        return self.control.stop_wheel()

    def _do_stop_all(self):
        return self.control.stop_all()

    def on_leave(self):
        """Another screen shows now, or the panel ends: every wheel stops and the bench closes."""
        self._message = ""
        self.hub.bench_leave()
