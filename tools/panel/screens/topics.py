"""Topics (F6): every topic with its rate. Not built yet, this holds its place."""

from textual.app import ComposeResult
from textual.widgets import Static

from .base import PanelScreen


class TopicsScreen(PanelScreen):
    """The Topics screen: every topic with its rate.

    Example:
        TopicsScreen(hub)
    """

    def compose(self) -> ComposeResult:
        yield Static("[dim]Topics: every topic with its rate. Built in a later step.[/dim]")

    def update_from(self, snapshot):
        """Nothing to draw yet."""
