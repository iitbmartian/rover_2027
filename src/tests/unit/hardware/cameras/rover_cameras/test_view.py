"""Keys, the caption and the window's click maths of the viewer."""

import pytest
from rover_cameras.view.caption import Caption
from rover_cameras.view.keys import ArrowCodes, Jog, KeyMap, Quit, Target, Unknown
from rover_cameras.view.window import NoDisplayError, OpenCvWindow

pytestmark = pytest.mark.unit

KEYS = KeyMap(ArrowCodes(left=101, right=102, up=103, down=104))


@pytest.mark.parametrize(
    "code,jog",
    [(101, ("pan", -1.0)), (102, ("pan", 1.0)), (103, ("tilt", 1.0)), (104, ("tilt", -1.0))],
)
def test_the_arrows_jog_pan_and_tilt(code, jog):
    assert KEYS.read(code) == Jog(*jog)


@pytest.mark.parametrize("code", [ord("q"), 27])
def test_q_and_escape_quit(code):
    assert KEYS.read(code) == Quit()


def test_the_digits_pick_a_target_from_zero():
    assert [KEYS.read(ord(c)) for c in "159"] == [Target(0), Target(4), Target(8)]


def test_other_keys_are_ignored_and_an_unknown_wide_code_is_reported():
    assert KEYS.read(-1) is None
    assert KEYS.read(ord("0")) is None
    assert KEYS.read(ord("x")) is None
    assert KEYS.read(70000) == Unknown(70000)


def test_the_arrow_codes_come_from_the_settings():
    other = KeyMap(ArrowCodes(left=1, right=2, up=3, down=4))
    assert other.read(1) == Jog("pan", -1.0)
    assert other.read(101) is None


CAPTION = Caption(stale_after=1.0)
NAMES = ["cam1", "cam2"]


def test_the_caption_says_what_is_shown_and_which_camera_turns():
    assert CAPTION.text(NAMES, 0, 0, 0.1) == "grid   arrows turn cam1   keys 1-2 pick, q quits"
    assert CAPTION.text(NAMES, 2, 1, 0.1).startswith("cam2 large   arrows turn cam2")


def test_a_picture_that_is_old_or_missing_is_announced():
    assert CAPTION.text(NAMES, 0, 0, 5.0).startswith("NO PICTURE")
    assert CAPTION.text(NAMES, 0, 0, None).startswith("NO PICTURE")
    assert not CAPTION.text(NAMES, 0, 0, 1.0).startswith("NO PICTURE")


def test_the_caption_copes_with_no_names_and_a_mode_beyond_them():
    assert "waiting for the camera names" in CAPTION.text([], 0, 0, 0.0)
    assert "mode 5" in CAPTION.text(NAMES, 5, 0, 0.0)
    assert "arrows turn ?" in CAPTION.text(NAMES, 0, 7, 0.0)


def test_a_click_is_a_fraction_of_the_picture_not_of_the_window():
    assert OpenCvWindow.fractions(480, 135, (540, 960, 3)) == (0.5, 0.25)
    assert OpenCvWindow.fractions(0, 0, (360, 640, 3)) == (0.0, 0.0)


def test_there_is_no_window_without_a_display(monkeypatch):
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    with pytest.raises(NoDisplayError, match="needs a display"):
        OpenCvWindow("title")
