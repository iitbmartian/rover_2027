"""What every screen has: the hub, a refresh hook and a hook for leaving."""

from textual.containers import Container


class PanelScreen(Container):
    """A screen of the panel. The app calls update_from(snapshot) at most 10 times a second while
    the screen shows, and leave_screen() when another screen takes its place.

    Example:
        class RunScreen(PanelScreen):
            def update_from(self, snapshot): ...
    """

    def __init__(self, hub, **kwargs):
        super().__init__(**kwargs)
        self.hub = hub

    def update_from(self, snapshot):
        """Draw what the snapshot says. Does nothing here."""

    def leave_screen(self):
        """Another screen shows now. Does nothing here. Not named on_leave: Textual calls that
        each time the mouse leaves the screen or a widget in it."""

    def take_key(self, event) -> bool:
        """A key that no widget of the screen had: True when the screen used it. The app gives
        it here wherever the focus is, the tab bar too."""
        return False
