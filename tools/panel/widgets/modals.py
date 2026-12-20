"""Questions and help that stand over a screen."""

from textual.app import ComposeResult
from textual.containers import Horizontal, Vertical, VerticalScroll
from textual.screen import ModalScreen
from textual.widgets import Button, Label, Static

from .words import EventWords

HELP = """\
[b]Keys on every screen[/b]
  F1-F6   screens          X   brake on or off
  R       record on or off T   next theme
  ?       this help        Q   quit the panel
  V       sounds on or off Ctrl+X  stop all (asks first)
  Ctrl+L  all events; a line with ♪ says why it beeped
  Capital and small letters do the same.

[b]Overview[/b]
  Enter   process up or down F   full set      B   bench set
  W A S D drive while a key repeats, the rover stops 0.3 s after the last repeat
  1-4     steering mode    + -  speed scale   J   keys or joystick   Space  stop driving

[b]Run[/b]  U up   D down   E restart   L follow the log   / filter   Enter nodes
[b]Bench[/b]  Space stops every board   P stops this one   W board   M mode   U loops
  Only the buttons run a motor there
[b]Hardware[/b]  G start   K stop   E restart a board   D doctor   H health
[b]Params[/b]  Enter edit   / search   ^A apply   ^S save   ^E apply and restart   ^Z revert
[b]Topics[/b]  / filter   Enter shows the messages of a topic

Nothing engages the brake by itself: only you, with X.
[b]Quitting the panel stops nothing on the rover[/b]: processes, brake and recording stay."""


class Confirm(ModalScreen):
    """A question with Yes and No. Dismisses with True or False."""

    DEFAULT_CSS = """
    Confirm { align: center middle; }
    Confirm > Vertical {
        width: 64; height: auto; padding: 1 2; border: thick $accent; background: $surface;
    }
    Confirm Label { width: 100%; }
    Confirm Horizontal { height: 3; margin-top: 1; align-horizontal: center; }
    Confirm Button { margin: 0 2; }
    """
    BINDINGS = [
        ("y,Y", "answer(True)", "Yes"),
        ("n,N", "answer(False)", "No"),
        ("escape", "answer(False)", "No"),
    ]

    def __init__(self, question):
        super().__init__()
        self._question = question

    def compose(self) -> ComposeResult:
        with Vertical():
            yield Label(self._question)
            with Horizontal():
                yield Button("Yes (y)", id="yes", variant="warning")
                yield Button("No (n)", id="no", variant="primary")

    def on_mount(self):
        self.query_one("#no", Button).focus()

    def on_button_pressed(self, event):
        self.dismiss(event.button.id == "yes")

    def action_answer(self, yes: bool):
        self.dismiss(yes)


class EventsLog(ModalScreen):
    """Every event kept, newest last, with the reason of each sound.

    events(): the events now. It follows them while the last line shows.
    """

    DEFAULT_CSS = """
    EventsLog { align: center middle; }
    EventsLog > VerticalScroll {
        width: 90%; height: 80%; padding: 0 1; border: thick $accent; background: $surface;
    }
    EventsLog Static { height: auto; }
    """
    BINDINGS = [
        ("escape", "app.pop_screen", "Close"),
        ("ctrl+l", "app.pop_screen", "Close"),
        ("q,Q", "app.pop_screen", "Close"),
    ]
    LOOK = 0.5  # s

    def __init__(self, events):
        super().__init__()
        self._events, self._seen = events, None

    def compose(self) -> ComposeResult:
        with VerticalScroll() as box:
            box.border_title = "Events, ♪ is a sound"
            box.border_subtitle = "Esc closes this"
            yield Static()

    def on_mount(self):
        self._look()
        self.set_interval(self.LOOK, self._look)

    def _look(self):
        events = self._events()
        if events == self._seen:
            return
        box = self.query_one(VerticalScroll)
        follow = self._seen is None or box.is_vertical_scroll_end
        self._seen = events
        words = EventWords.lines(events)
        words.no_wrap, words.overflow = False, "fold"
        self.query_one(Static).update(words)
        if follow:
            box.scroll_end(animate=False)


class Help(ModalScreen):
    """The keys, and what quitting does."""

    DEFAULT_CSS = """
    Help { align: center middle; }
    Help > Static {
        width: 96; height: auto; padding: 0 2; border: thick $accent; background: $surface;
    }
    """
    BINDINGS = [
        ("escape", "app.pop_screen", "Close"),
        ("question_mark", "app.pop_screen", "Close"),
        ("q,Q", "app.pop_screen", "Close"),
    ]

    def compose(self) -> ComposeResult:
        yield Static(HELP + "\n\n[dim]Esc closes this[/dim]")
