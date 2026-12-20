"""The input boxes of the Bench screen."""

from textual.app import ComposeResult
from textual.containers import Horizontal
from textual.widgets import Input, Label

NUMBER_CHARS = set("0123456789+-.eE")


class NumberInput(Input):
    """A box for one number. It keeps only the characters of a number: any other key goes on to
    the screen and the app, so X, R, T and the others work with the cursor in it.

    Example:
        NumberInput("0.20", id="f-first")
    """

    def __init__(self, value, **kwargs):
        super().__init__(value, compact=True, select_on_focus=True, **kwargs)

    def check_consume_key(self, key, character) -> bool:
        """Only the characters of a number are the box's: Space and the letters stay bindings."""
        return character is not None and character in NUMBER_CHARS

    async def _on_key(self, event):
        if event.is_printable and event.character not in NUMBER_CHARS:
            event.prevent_default()  # not ours: no stop(), so it bubbles up


class Field(Horizontal):
    """A label and its number box on one line.

    Example:
        Field("M1 duty", "0.20", "f-first")
    """

    DEFAULT_CSS = """
    Field { height: 1; }
    Field Label { width: 14; }
    Field NumberInput { width: 12; }
    """

    def __init__(self, label, value, field_id):
        super().__init__()
        self._label, self._value, self._field_id = label, value, field_id

    def compose(self) -> ComposeResult:
        yield Label(self._label)
        yield NumberInput(self._value, id=self._field_id)
