"""A bordered box with a title."""

from textual.containers import Vertical


class Box(Vertical):
    """The frame of every part of a screen: a round border and its title in the border."""

    DEFAULT_CSS = """
    Box {
        border: round $primary;
        border-title-color: $accent;
        border-title-style: bold;
        padding: 0 1;
        height: 1fr;
        width: 1fr;
    }
    """

    def __init__(self, title, *children, **kwargs):
        super().__init__(*children, **kwargs)
        self.border_title = title
