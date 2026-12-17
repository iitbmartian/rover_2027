"""Hardware (F4): CAN buses, boards, battery and computers. Not built yet, this holds its place."""

from textual.app import ComposeResult
from textual.widgets import Static

from .base import PanelScreen


class HardwareScreen(PanelScreen):
    """The Hardware screen: CAN buses, boards, battery and computers.

    Example:
        HardwareScreen(hub)
    """

    def compose(self) -> ComposeResult:
        yield Static("[dim]Hardware: built in a later step.[/dim]")

    def update_from(self, snapshot):
        """Nothing to draw yet."""
