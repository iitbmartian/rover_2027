"""The two input lines of the Params screen: the value being edited and the search."""

from textual.binding import Binding
from textual.widgets import Input


class ParamInput(Input):
    """A text line. Typing is the line's: X, R, T and the other panel keys type their letter. The
    keys that are the line's own in a plain Input but the panel's here (Ctrl+A apply, Ctrl+E apply
    and restart, Ctrl+S save, Ctrl+Z revert, Ctrl+X stop all) go to the screen. Esc leaves.

    Example:
        ValueInput(id="p-value")
    """

    BINDINGS = [
        Binding("ctrl+a", "panel('apply')", "Apply", show=False),
        Binding("ctrl+e", "panel('restart')", "Apply and restart", show=False),
        Binding("ctrl+s", "panel('save')", "Save", show=False),
        Binding("ctrl+z", "panel('revert')", "Revert", show=False),
        Binding("ctrl+x", "app.ask('stop')", "Stop all", show=False),
        Binding("escape", "panel('leave_input')", "Back", show=False),
    ]
    DEFAULT_CSS = """
    ParamInput { height: 1; border: none; padding: 0 1; background: $boost; }
    ParamInput:focus { border: none; }
    """

    def __init__(self, placeholder="", **kwargs):
        super().__init__(placeholder=placeholder, compact=True, select_on_focus=True, **kwargs)

    def action_panel(self, name):
        screen = self.app.screen_now
        getattr(screen, f"action_{name}")(self) if name == "leave_input" else getattr(
            screen, f"action_{name}"
        )()


class ValueInput(ParamInput):
    """The line where the value of the selected row is typed. Enter keeps it."""


class SearchInput(ParamInput):
    """The search line: a name, a node or a meaning."""
