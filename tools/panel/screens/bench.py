"""Bench (F3): one wheel by hand, with its graph. Not built yet, this holds its place."""

from textual.app import ComposeResult
from textual.widgets import Static

from .base import PanelScreen


class BenchScreen(PanelScreen):
    """The Bench screen: one wheel by hand, with its graph.

    Example:
        BenchScreen(hub)
    """

    def compose(self) -> ComposeResult:
        yield Static("[dim]Bench: one wheel by hand, with its graph. Built in a later step.[/dim]")

    def update_from(self, snapshot):
        """Nothing to draw yet."""
