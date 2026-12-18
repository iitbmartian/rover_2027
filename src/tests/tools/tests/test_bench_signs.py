"""The bench windows read the wheels as wheel_boards does: signs and scales of the target file."""

import math
import sys

import pytest
from processes_fakes import REPO

sys.path.insert(0, str(REPO / "tools/pi"))
pytest.importorskip("rover_configs")
from bench.command_signs import TARGET_FILE, CommandSigns  # noqa: E402

pytestmark = pytest.mark.unit


def test_a_reading_gets_the_sign_and_scale_of_its_joint():
    signs = CommandSigns({"fr_drive": {"read_sign": -1.0, "read_scale": 1.9}, "fl_steer": {}})
    assert signs.reading("fr_drive", -1.0) == pytest.approx(1.9)
    assert signs.reading("fl_steer", 0.5) == 0.5 and signs.reading("br_steer", 0.5) == 0.5
    assert math.isnan(signs.reading("fr_drive", math.nan))  # unknown stays unknown


def test_the_rover_file_gives_fr_its_scale():
    signs = CommandSigns.load(REPO / "configs" / TARGET_FILE)
    assert signs.reading("fr_drive", -1.0) == pytest.approx(1.9)
    assert signs.of("bl_drive") == -1.0
