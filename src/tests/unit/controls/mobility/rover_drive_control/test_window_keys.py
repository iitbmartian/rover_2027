"""Which keys the window ignores after Space, a mode switch or an e-stop. No display needed."""

from types import SimpleNamespace

import pytest
from rover_drive_control.window import DRIVE_KEYS, TeleopGUI

pytestmark = pytest.mark.unit


def window(held=(), releasing=()):
    cancelled = []
    return SimpleNamespace(
        keys={k: k in held for k in DRIVE_KEYS},
        _release_timers={k: f"timer_{k}" for k in releasing},
        _suppressed=set(),
        root=SimpleNamespace(after_cancel=cancelled.append),
        cancelled=cancelled,
    )


def press(win, key):
    TeleopGUI._mark(win, key, True)
    return win.keys[key]


def test_a_key_that_is_not_held_works_at_its_next_press():
    win = window()
    TeleopGUI._clear_drive_keys(win)
    assert press(win, "w") is True


def test_a_held_key_stays_ignored_until_it_is_released():
    win = window(held=("w",))
    TeleopGUI._clear_drive_keys(win)
    assert win.keys["w"] is False
    assert press(win, "w") is False  # autorepeat of the key still held
    assert press(win, "d") is True  # the others were not held
    TeleopGUI._confirm_release(win, "w")
    assert press(win, "w") is True


def test_a_key_whose_release_is_not_confirmed_yet_counts_as_held():
    win = window(releasing=("a",))
    TeleopGUI._clear_drive_keys(win)
    assert win.cancelled == ["timer_a"]
    assert press(win, "a") is False
