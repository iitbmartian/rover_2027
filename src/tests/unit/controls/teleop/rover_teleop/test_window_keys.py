"""Which keys the window ignores after Space, a mode switch or an e-stop. No display needed."""

import pytest
from rover_teleop.keyboard.key_state import KeyState

pytestmark = pytest.mark.unit


def state(held=(), releasing=()):
    cancelled = []
    keys = KeyState(lambda ms, fn, key: f"timer_{key}", cancelled.append, lambda: 250)
    for key in held + releasing:
        keys.press(key)
    for key in releasing:
        keys.release(key)
    return keys, cancelled


def press(keys, key):
    keys.press(key)
    return keys.down[key]


def test_a_key_that_is_not_held_works_at_its_next_press():
    keys, _ = state()
    keys.clear_motion_keys()
    assert press(keys, "w") is True


def test_a_held_key_stays_ignored_until_it_is_released():
    keys, _ = state(held=("w",))
    keys.clear_motion_keys()
    assert keys.down["w"] is False
    assert press(keys, "w") is False  # autorepeat of the key still held
    assert press(keys, "d") is True  # the others were not held
    keys.confirm_release("w")
    assert press(keys, "w") is True


def test_a_key_whose_release_is_not_confirmed_yet_counts_as_held():
    keys, cancelled = state(releasing=("a",))
    keys.clear_motion_keys()
    assert cancelled == ["timer_a"]
    assert press(keys, "a") is False


def test_losing_focus_releases_everything():
    keys, _ = state(held=("w", "shift"))
    keys.clear_all()
    assert not any(keys.down.values())


def test_an_arm_key_is_dropped_on_a_stop_like_a_drive_key():
    cancelled = []
    keys = KeyState(lambda ms, fn, key: f"timer_{key}", cancelled.append, lambda: 250, "wasdrf")
    keys.press("r")
    keys.clear_motion_keys()
    assert keys.down["r"] is False
    keys.press("r")
    assert keys.down["r"] is False  # still held, so still ignored
    keys.confirm_release("r")
    keys.press("r")
    assert keys.down["r"] is True
