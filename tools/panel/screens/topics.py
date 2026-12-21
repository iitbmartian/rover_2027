"""Topics (F6): every topic with its type, rate and a rate sparkline, and the echo of one."""

import time

from rich.text import Text
from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, VerticalScroll
from textual.widgets import Static

from ..data.topics_data import TopicFilter, TopicWords
from ..widgets.box import Box
from ..widgets.still import StillText
from ..widgets.topics_table import TopicFilterInput, TopicTable
from .base import PanelScreen

ECHO_EVERY = 0.2  # s: the echo is drawn at most 5 times a second
KEYS = {"slash": "filter"}


class TopicsScreen(PanelScreen):
    """The list on the left, the echo of the selected topic on the right. / filters, Enter echoes.
    The hub subscribes only while this screen shows; the title says "searching" at first.

    Example:
        TopicsScreen(hub)
    """

    can_focus = False
    BINDINGS = [
        Binding("slash", "filter", "Filter"),
    ]
    DEFAULT_CSS = """
    TopicsScreen { layout: horizontal; }
    #t-list { width: 2fr; }
    #t-echo { width: 1fr; }
    #t-filter { dock: top; }
    #t-head { height: 2; color: $text-muted; }
    #t-scroll { height: 1fr; scrollbar-size-vertical: 1; }
    """

    def __init__(self, hub, **kwargs):
        super().__init__(hub, **kwargs)
        self._watching = False
        self._topics, self._echo = (), ""
        self._text, self._drawn_at = "", -ECHO_EVERY

    def compose(self) -> ComposeResult:
        with Horizontal():
            with Box("Topics", id="t-list"):
                yield TopicTable(id="t-table")  # first: it takes the focus when the screen opens
                yield TopicFilterInput(id="t-filter")
            with Box("Echo", id="t-echo"):
                yield StillText(id="t-head")
                with VerticalScroll(id="t-scroll"):
                    yield StillText(id="t-body")

    # -- the subscriptions: only while this screen shows ------------------------------------------
    def leave_screen(self):
        if self._watching:
            self._watching = False
            self.hub.topics_watch(False)
        self._echo = ""

    def update_from(self, snap):
        if not self._watching:
            self._watching = True
            self.hub.topics_watch(True)
        self._topics = self.hub.topics_list()
        table = self.query_one("#t-table", TopicTable)
        shown = TopicFilter.apply(self._topics, self.query_one("#t-filter").value)
        table.show(shown)
        searching = ", searching" if self.hub.topics_searching() else ""
        self.query_one("#t-list", Box).border_title = (
            f"Topics {len(shown)} of {len(self._topics)}{searching}"
        )
        self._draw_echo()

    # -- the echo -------------------------------------------------------------------------------
    def _draw_echo(self, now=None):
        now = time.monotonic() if now is None else now
        box = self.query_one("#t-echo", Box)
        head = self.query_one("#t-head", Static)
        body = self.query_one("#t-body", Static)
        if not self._echo:
            box.border_title = "Echo"
            head.update("Enter on a topic shows its latest message.")
            body.update("")
            return
        topic = next((t for t in self._topics if t.name == self._echo), None)
        box.border_title = f"Echo: {self._echo}"
        if topic is not None:
            head.update(f"{topic.type}\n{TopicWords.hz(topic.hz)} Hz")
        if now - self._drawn_at < ECHO_EVERY:
            return
        self._drawn_at = now
        self._text = self.hub.topics_message(self._echo)
        body.update(Text(self._text or "no message yet"))

    def on_data_table_row_selected(self, event):
        event.stop()
        self._echo, self._drawn_at = event.control.cursor_name, -ECHO_EVERY
        self._draw_echo()

    def on_input_changed(self, event):
        event.stop()
        self.query_one("#t-table", TopicTable).show(TopicFilter.apply(self._topics, event.value))

    # -- keys -----------------------------------------------------------------------------------
    def take_key(self, event) -> bool:
        """The keys of this screen while the focus is on the tab bar or elsewhere."""
        if self.app.screen is not self.screen or self.has_focus_within:
            return False
        if KEYS.get(event.key.lower()) is None:
            return False
        self.action_filter()
        return True

    def action_filter(self):
        self.query_one("#t-filter").focus()
