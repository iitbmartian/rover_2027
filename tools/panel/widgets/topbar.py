"""The bar at the top of every screen."""

from textual.widgets import Static

from .words import TopBarText


class TopBar(Static):
    """Brake, battery, CAN buses, processes, recording and the clock."""

    DEFAULT_CSS = """
    TopBar { height: 1; background: $panel; width: 100%; }
    """

    def __init__(self, **kwargs):
        super().__init__("", **kwargs)
        self.text = ""

    def update_from(self, snapshot):
        line = TopBarText.line(snapshot)
        if line.plain != self.text:
            self.text = line.plain
            self.update(line)
