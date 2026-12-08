"""The terminal teleop reads arrow keys and other escape sequences as no key at all."""

import pytest
from rover_teleop.keyboard.escape_filter import EscapeFilter

pytestmark = pytest.mark.unit


def keys(text):
    filt = EscapeFilter()
    return [c for c in (filt.feed(ch) for ch in text) if c is not None]


@pytest.mark.parametrize("seq", ["\x1b[A", "\x1b[B", "\x1b[C", "\x1b[D", "\x1bOA", "\x1b[1;5C"])
def test_an_escape_sequence_gives_no_key(seq):
    assert keys(seq) == []


def test_keys_around_an_escape_sequence_still_count():
    assert keys("w\x1b[Dd") == ["w", "d"]


def test_an_escape_followed_by_an_ordinary_key_keeps_the_key():
    assert keys("\x1bw") == ["w"]
