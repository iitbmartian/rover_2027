"""Params (F5): the parameter tree, rover and file values. Not built yet, this holds its place."""

from textual.app import ComposeResult
from textual.widgets import Static

from .base import PanelScreen


class ParamsScreen(PanelScreen):
    """The Params screen: the parameter tree, with rover and file values.

    Example:
        ParamsScreen(hub)
    """

    def compose(self) -> ComposeResult:
        yield Static("[dim]Params: built in a later step.[/dim]")

    def update_from(self, snapshot):
        """Nothing to draw yet."""
