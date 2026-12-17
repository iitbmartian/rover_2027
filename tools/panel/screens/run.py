"""Run (F2): levels with their nodes and the live log. Not built yet, this holds its place."""

from textual.app import ComposeResult
from textual.widgets import Static

from .base import PanelScreen


class RunScreen(PanelScreen):
    """The Run screen: levels with their nodes and the live log.

    Example:
        RunScreen(hub)
    """

    def compose(self) -> ComposeResult:
        yield Static("[dim]Run: built in a later step.[/dim]")

    def update_from(self, snapshot):
        """Nothing to draw yet."""
