"""Text that is drawn again only when it changed."""

from rich.text import Text
from textual.widgets import Static


class StillText(Static):
    """A Static whose update() does nothing for the words and colours it already shows. The screens
    are updated ten times a second, and each drawing costs far more than the comparison.

    Example:
        text.update("24.6 V")
        text.update("24.6 V")  # draws nothing
    """

    _shown = None

    def update(self, content="", **kwargs):
        seen = (content.plain, tuple(content.spans)) if isinstance(content, Text) else content
        if seen != self._shown:
            self._shown = seen
            super().update(content, **kwargs)
