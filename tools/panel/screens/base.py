"""What every screen has: the hub, a refresh hook and a hook for leaving."""

from textual.containers import Container


class PanelScreen(Container):
    """A screen of the panel. The app calls update_from(snapshot) at most 10 times a second while
    the screen shows, and on_leave() when another screen takes its place.

    Example:
        class RunScreen(PanelScreen):
            def update_from(self, snapshot): ...
    """

    def __init__(self, hub, **kwargs):
        super().__init__(**kwargs)
        self.hub = hub

    def update_from(self, snapshot):
        """Draw what the snapshot says. Does nothing here."""

    def on_leave(self):
        """Another screen shows now. Does nothing here."""
