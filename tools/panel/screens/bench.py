"""Bench (F3): any board by hand with one form, its readings and its graph."""

import time

from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, Vertical
from textual.widgets import Button, Input, Label, Static

from ..data.bench_data import DUTY, LOOPS, BenchControl, BenchFiles, BenchView, PlotHistory
from ..data.snapshot import UP
from ..widgets.bench_inputs import Field
from ..widgets.bench_words import BenchWords
from ..widgets.box import Box
from ..widgets.graph import TracePlot
from ..widgets.still import StillText
from .base import PanelScreen

GRAPH_EVERY = 3  # updates between two redraws of the graph: it costs the most
SECONDS = 10  # of the graph
# keys of this screen that change or stop something: the focus must not be in a box
KEYS = {
    "w": "board",
    "m": "mode",
    "p": "stop_board",
    "u": "loops_up",
}
BUTTONS = {
    "b-first": "first",
    "b-second": "second",
    "b-all": "all",
    "b-stop": "stop_board",
    "bench-stop-all": "stop_all",
    "bench-mode-duty": "duty_mode",
    "bench-mode-loops": "loops_mode",
}
BOXES = ("f-first", "f-second")  # a board has one or two motors
COLOURS = (("cyan", "left"), ("green", "right"))  # of the two readings in the graph


class BenchScreen(PanelScreen):
    """The Bench screen. Polling the hub at the refresh rate is what keeps the boards running:
    BenchSession stops them a second after the polls stop. Leaving the screen shuts the bench.

    Every board has the same form: the names in a row, one box per motor, the seconds, a button per
    motor and one for both. BenchSession says which boxes, from configs/bench/boards.yaml.

    Space and Escape stop every board, also with the cursor in a box. No letter starts a motor, only
    the buttons do: on the Overview W A S D drive, so a habit must not spin a wheel here.
    Capital and small letters do the same.

    Example:
        BenchScreen(hub)
    """

    can_focus = False
    BINDINGS = [
        Binding("space", "stop_all", "STOP", priority=True),
        Binding("escape", "stop_all", "Stop all", show=False, priority=True),
        Binding("w,W", "key('w')", "Next board", show=False),
        Binding("m,M", "key('m')", "Mode", show=False),
        Binding("p,P", "key('p')", "Stop board", show=False),
        Binding("u,U", "key('u')", "Loops"),
    ]
    DEFAULT_CSS = """
    BenchScreen { layout: vertical; }
    #bench-choose { height: 3; }
    #bench-choose Button { margin: 0 1 0 0; width: auto; min-width: 6; }
    #bench-choose #bench-gap { width: 1fr; }
    #bench-main { height: 1fr; }
    #bench-left { width: 42; }
    #bench-form-box { height: auto; }
    .buttons { height: 1; margin-top: 1; }
    .buttons Button { margin: 0 1 0 0; width: auto; min-width: 7; }
    .hint { height: 3; color: $text-muted; }
    #bench-readings-box { width: 1fr; }
    #bench-plot-box { height: 1fr; min-height: 6; }
    #bench-bottom { height: 3; }
    #bench-stop-all { width: 24; height: 3; }
    #bench-reason { width: 1fr; height: 3; padding: 1 1 0 1; }
    """

    def __init__(self, hub, **kwargs):
        super().__init__(hub, **kwargs)
        self.control = BenchControl(hub, BenchFiles.boards())
        self.history = PlotHistory()
        self._message = ""
        self._updates = 0
        self._loops_up = False
        self._labels = {}
        self._form = None  # (board, its boxes, timed) that the boxes show now
        self._typed = {}  # the same: the texts left in them

    def compose(self) -> ComposeResult:
        with Box("Board (W) and mode (M)", id="bench-choose"), Horizontal():
            for name in self.control.boards:
                yield Button(name, id=f"bench-board-{name}", compact=True)
            yield Static(id="bench-gap")
            yield Button("Duty", id="bench-mode-duty", compact=True)
            yield Button("Angle+speed", id="bench-mode-loops", compact=True)
        with Horizontal(id="bench-main"):
            with Vertical(id="bench-left"):
                with Box("Run", id="bench-form-box"):
                    yield Field("", "", "f-first")
                    yield Field("", "", "f-second")
                    yield Field("seconds", "", "f-secs")
                    with Horizontal(classes="buttons"):
                        yield Button("", id="b-first", compact=True)
                        yield Button("", id="b-second", compact=True)
                        yield Button("Both", id="b-all", compact=True)
                        yield Button("Stop", id="b-stop", compact=True, variant="error")
                    yield StillText(id="bench-hint", classes="hint")
                with Box("Graph", id="bench-plot-box"):
                    yield TracePlot(id="bench-plot")
            with Box("Readings", id="bench-readings-box"):
                yield StillText(id="bench-readings")
        with Horizontal(id="bench-bottom"):
            yield Button("STOP ALL (Space)", id="bench-stop-all", variant="error")
            yield StillText(id="bench-reason")

    def on_mount(self):
        self._paint_choice()

    # -- what the app tells us -----------------------------------------------------------------
    def update_from(self, snap):
        self._updates += 1
        now = time.monotonic()
        view = self.control.poll()
        self.history.add(view, now)
        self._loops_up = any(p.name == "loops" and p.state == UP for p in snap.processes)
        self._show_board()
        self._board_labels(view)
        if self._updates % GRAPH_EVERY == 1:
            self._graph(now)

    def _show_board(self):
        """The readings, the form and the words of the chosen board."""
        board = self.control.board
        self.query_one("#bench-readings", Static).update(BenchWords.readings(board))
        self.query_one("#bench-hint", Static).update(BenchWords.limits(board))
        self._show_form(board)
        self._show_reason()

    def _show_reason(self):
        control = self.control
        text = BenchWords.reason(self._message, control.view, control.board, self._loops_up)
        self.query_one("#bench-reason", Static).update(text)

    def _show_form(self, board):
        """The boxes of the board, each with what was last typed for it, else its start value."""
        if board is None:
            return
        form = (board.name, board.boxes, board.timed)
        if form == self._form:
            return
        if self._form is not None:
            self._typed[self._form] = self._texts()
        self._form = form
        starts = [f"{box.default:g}" for box in board.boxes] + [""] * len(BOXES)
        texts = self._typed.get(form, (*starts[: len(BOXES)], f"{board.seconds:g}"))
        for index, field in enumerate(BOXES):
            box = board.boxes[index] if index < len(board.boxes) else None
            self._field(field, texts[index], f"{box.name} {box.unit}" if box else "", bool(box))
            button = self.query_one(f"#b-{field.removeprefix('f-')}", Button)
            button.label = box.name if box else ""
            button.display = len(board.boxes) > 1 and not board.together
            button.refresh(layout=True)  # the width follows the new name
        self._field("f-secs", texts[-1], "seconds", board.timed)
        self.query_one("#b-all", Button).label = (
            "Both" if len(board.boxes) > 1 and not board.together else "Run"
        )
        self.query_one("#bench-form-box").border_title = f"Run {board.name}"
        names = [f"{p.name} {c}" for p, (c, _) in zip(board.plots, COLOURS, strict=False)]
        title = ", ".join(names) or "no reading to draw"
        self.query_one("#bench-plot-box").border_title = f"{board.name}: {title}"
        self._has_modes(board.loops)

    def _texts(self) -> tuple:
        return tuple(self._value(name) for name in (*BOXES, "f-secs"))

    def _field(self, name, text, label, shown):
        box = self.query_one(f"#{name}", Input)
        box.value = text
        box.parent.display = shown
        box.parent.query_one(Label).update(label)

    def _has_modes(self, loops):
        for name in ("bench-mode-duty", "bench-mode-loops"):
            self.query_one(f"#{name}", Button).disabled = not loops

    def _board_labels(self, view):
        """A dot before the name of every board that runs, in the space kept for it."""
        for name in self.control.boards:
            board = view.board(name)
            label = f"●{name}" if board is not None and board.active else f" {name}"
            if self._labels.get(name) != label:
                self._labels[name] = label
                self.query_one(f"#bench-board-{name}", Button).label = label

    def _paint_choice(self):
        for name in self.control.boards:
            chosen = name == self.control.chosen
            button = self.query_one(f"#bench-board-{name}", Button)
            button.variant = "primary" if chosen else "default"
        for mode, name in ((DUTY, "bench-mode-duty"), (LOOPS, "bench-mode-loops")):
            chosen = mode == self.control.mode
            self.query_one(f"#{name}", Button).variant = "primary" if chosen else "default"

    def _graph(self, now):
        board = self.control.board
        if board is None:
            return
        lines = []
        for (_, _, trace, target), (colour, side) in zip(
            self.history.traces(board, now), COLOURS, strict=False
        ):
            lines += [(target, "white", side), (trace, colour, side)]
        self.query_one("#bench-plot", TracePlot).draw(lines, SECONDS)

    # -- keys ----------------------------------------------------------------------------------
    def take_key(self, event) -> bool:
        """Space and Escape stop every board, wherever the focus is; the letters of KEYS when the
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
        if name.startswith("bench-board-"):
            self.control.chosen = name.removeprefix("bench-board-")
            self._message = ""
            self._chose()
        else:
            self._act(BUTTONS[name])

    def action_stop_all(self):
        self._act("stop_all")

    def _act(self, name):
        """One thing the person asked for. A refusal shows its reason; anything else clears it."""
        method = getattr(self, f"_do_{name}")
        self._message = method() or ""
        self._show_reason()

    def _chose(self):
        self._paint_choice()
        self._show_board()  # at once: a button must never run the board shown before

    def _do_board(self):
        self.control.next_board()
        self._chose()

    def _do_mode(self):
        self._set_mode(LOOPS if self.control.mode == DUTY else DUTY)

    def _do_duty_mode(self):
        self._set_mode(DUTY)

    def _do_loops_mode(self):
        self._set_mode(LOOPS)

    def _set_mode(self, mode):
        self.control.mode = mode
        self.control.poll()  # the session stops what runs and gives the boxes of the mode
        self._chose()

    def _do_loops_up(self):
        self.hub.process_up("loops")

    def _value(self, field):
        return self.query_one(f"#{field}", Input).value

    def _do_first(self):
        return self._run(BOXES[:1])

    def _do_second(self):
        return self._run(BOXES[1:])

    def _do_all(self):
        return self._run(BOXES)

    def _run(self, fields):
        """Run the chosen board with some of its boxes."""
        board = self.control.board
        if board is None:
            return self.control.view.problem or "the bench is not ready"
        boxes = dict(zip(BOXES, board.boxes, strict=False))
        texts = {boxes[name].name: self._value(name) for name in fields if name in boxes}
        return self.control.run(texts, self._value("f-secs") if board.timed else None)

    def _do_stop_board(self):
        return self.control.stop_board()

    def _do_stop_all(self):
        return self.control.stop_all()

    @property
    def running(self) -> set:
        """The boards that run, as last shown here."""
        return {board.name for board in self.control.view.boards if board.active}

    def leave_screen(self):
        """Another screen shows now, or the panel ends: every board stops and the bench closes."""
        self._message = ""
        self.control.view = BenchView()
        self.hub.bench_leave()
