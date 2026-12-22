"""The panel: a Textual app with the top bar, the tabs, one screen at a time and the footer."""

import time

from textual.app import App, ComposeResult
from textual.binding import Binding
from textual.widgets import ContentSwitcher, Footer, Tab, Tabs

from .screens.bench import BenchScreen
from .screens.hardware import HardwareScreen
from .screens.overview import ASK, OverviewScreen
from .screens.params import ParamsScreen
from .screens.run import RunScreen
from .screens.topics import TopicsScreen
from .widgets.modals import Confirm, EventsLog, Help
from .widgets.topbar import TopBar

THEMES = (
    "flexoki",
    "tokyo-night",
    "gruvbox",
    "nord",
    "dracula",
    "catppuccin-mocha",
    "monokai",
    "textual-dark",
    "textual-light",
)
REFRESH = 0.1  # s between two updates of the screen: at most 10 a second


class PanelApp(App):
    """The whole panel.

    hub: what the screens read and ask (RoverHub, or FakeHub for --demo and tests).
    sounds: makes the PanelSounds from the terminal's bell; None: a silent panel.

    Example:
        PanelApp(FakeHub(), theme="flexoki").run()
    """

    TITLE = "rover"
    TABS = (
        ("overview", "F1 Overview", OverviewScreen),
        ("run", "F2 Run", RunScreen),
        ("bench", "F3 Bench", BenchScreen),
        ("hardware", "F4 Hardware", HardwareScreen),
        ("params", "F5 Params", ParamsScreen),
        ("topics", "F6 Topics", TopicsScreen),
    )
    CSS = """
    Screen { layout: vertical; }
    Tabs { height: 2; background: $surface; }
    Tab { padding: 0 2; }
    ContentSwitcher { height: 1fr; }
    Footer { height: 1; }
    """
    BINDINGS = [
        Binding("f1", "show('overview')", "Overview", show=False, priority=True),
        Binding("f2", "show('run')", "Run", show=False, priority=True),
        Binding("f3", "show('bench')", "Bench", show=False, priority=True),
        Binding("f4", "show('hardware')", "Hardware", show=False, priority=True),
        Binding("f5", "show('params')", "Params", show=False, priority=True),
        Binding("f6", "show('topics')", "Topics", show=False, priority=True),
        # capital and small letters do the same everywhere (Ram)
        Binding("x,X", "brake", "Brake"),
        Binding("ctrl+x", "ask('stop')", "Stop all"),
        Binding("r,R", "record", "Record"),
        Binding("t,T", "next_theme", "Theme"),
        Binding("v,V", "sounds", "Sounds", show=False),
        Binding("ctrl+l", "events", "Events", show=False),
        Binding("question_mark", "help", "Help"),
        Binding("q,Q", "quit", "Quit"),
    ]

    def __init__(self, hub, theme="flexoki", clock=time.monotonic, sounds=None):
        super().__init__()
        self._sounds = sounds(self.bell) if sounds else None
        self.hub, self._clock = hub, clock
        self._theme_name = theme
        self._snapshot = hub.snapshot()
        self._current = "overview"

    def compose(self) -> ComposeResult:
        yield TopBar(id="topbar")
        yield Tabs(*(Tab(label, id=name) for name, label, _ in self.TABS), id="tabs")
        with ContentSwitcher(initial="screen-overview", id="screens"):
            for name, _, kind in self.TABS:
                if kind is OverviewScreen:
                    yield kind(self.hub, clock=self._clock, id=f"screen-{name}")
                else:
                    yield kind(self.hub, id=f"screen-{name}")
        yield Footer()

    def on_mount(self):
        if self._theme_name in self.available_themes:
            self.theme = self._theme_name
        self.set_interval(REFRESH, self.refresh_screen)
        self.refresh_screen()
        if self._sounds and not self._sounds.on:
            self.notify("Sounds are off: V turns them on")

    def on_key(self, event):
        """A key that the focused widget left: the screen that shows may use it. In a terminal the
        focus can sit on the tab bar, and the drive keys must still drive."""
        if self.screen_now.take_key(event):
            event.stop()

    @property
    def screen_now(self):
        return self.query_one(f"#screen-{self._current}")

    def refresh_screen(self):
        """Read the hub once and give the snapshot to the bar and the screen that shows."""
        self._snapshot = snapshot = self.hub.snapshot()
        self._play(snapshot)
        bars = self.query(TopBar)
        if not bars:  # the first call can come before the widgets are there
            return
        bars.first().update_from(snapshot)
        self.screen_now.update_from(snapshot)

    def _play(self, snapshot):
        """The sound of what changed; also while a question or the help is open."""
        if self._sounds is None:
            return
        bench = self.screen_stack[0].query(BenchScreen)
        self._sounds.update(snapshot, bench.first().running if bench else ())

    # -- screens -------------------------------------------------------------------------------
    def action_show(self, name):
        self.query_one(Tabs).active = name

    def on_tabs_tab_activated(self, event):
        name = event.tab.id
        if name == self._current:
            return
        self.screen_now.leave_screen()
        self._current = name
        self.query_one(ContentSwitcher).current = f"screen-{name}"
        self.refresh_screen()
        for widget in self.screen_now.query("*"):
            if widget.can_focus:
                widget.focus()
                break

    # -- keys of every screen ------------------------------------------------------------------
    def action_ask(self, name):
        """Ctrl+X on any screen: stop all, asked first."""

        def answer(yes):
            if yes:
                self.hub.run_set(name)

        self.push_screen(Confirm(ASK[name]), answer)

    def action_brake(self):
        """X: brake on, or off when it is on. Only a person does this."""
        self.hub.request_brake(self._snapshot.brake is not True)

    def action_record(self):
        self.hub.set_recording(not self._snapshot.recording.on)

    def action_next_theme(self):
        names = [t for t in THEMES if t in self.available_themes]
        index = names.index(self.theme) + 1 if self.theme in names else 0
        self.theme = names[index % len(names)]

    def action_sounds(self):
        """V: the sounds off, or on again. The choice lasts."""
        if self._sounds is not None:
            self.notify("Sounds on" if self._sounds.toggle() else "Sounds off")

    def action_events(self):
        """Ctrl+L on any screen: every event, and why each sound was played."""
        self.push_screen(EventsLog(lambda: self._snapshot.events))

    def action_help(self):
        self.push_screen(Help())

    def action_quit(self):
        """Quit the panel. The rover keeps what runs on it."""
        self.screen_now.leave_screen()
        self.hub.close()
        self.exit()
