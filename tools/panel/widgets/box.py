"""A bordered box with a title."""

from textual.containers import Vertical


class Box(Vertical):
    """The frame of every part of a screen: a round border and its title in the border. A title
    that is set again to the same words draws nothing: the screens set theirs ten times a second."""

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

    def __setattr__(self, name, value):
        if name in ("border_title", "border_subtitle"):
            said = self.__dict__.setdefault("_said", {})
            if name in said and said[name] == value:
                return
            said[name] = value
        super().__setattr__(name, value)
