"""What every test of the panel's screens needs."""

import pytest
from textual.widgets import Button


@pytest.fixture(autouse=True)
def buttons_take_every_click(monkeypatch):
    """A button shows a press for 0.2 s and ignores clicks meanwhile. A test that clicks it twice
    was faster than that on some computers."""
    monkeypatch.setattr(Button, "_start_active_affect", lambda self: None)
