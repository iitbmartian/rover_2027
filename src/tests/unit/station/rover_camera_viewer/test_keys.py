"""What each key of the viewer window does."""

import pytest
from rover_camera_viewer.view.keys import PAN, TILT, Key, KeyMap

pytestmark = pytest.mark.unit

KEYS = KeyMap({"left": 65361, "up": 65362, "right": 65363, "down": 65364})


@pytest.mark.parametrize(
    "code,jog", [(65361, (PAN, -1)), (65363, (PAN, 1)), (65362, (TILT, 1)), (65364, (TILT, -1))]
)
def test_arrows_jog_also_with_num_lock_on(code, jog):
    assert KEYS.read(code) == KEYS.read(code | 0x100000) == Key("jog", jog)


def test_digits_select_and_q_or_escape_quit():
    assert KEYS.read(ord("1")) == Key("select", 0)
    assert KEYS.read(ord("9")) == Key("select", 8)
    assert KEYS.read(ord("q")) == KEYS.read(27) == KEYS.read(0x100000 | ord("q")) == Key("quit")


def test_an_unknown_extended_key_is_reported_and_a_letter_is_ignored():
    assert KEYS.read(0x1000012) == Key("unknown", 0x1000012)
    assert KEYS.read(ord("a")) is None
