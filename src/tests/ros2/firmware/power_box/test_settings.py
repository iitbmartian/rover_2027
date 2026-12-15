import sys
from pathlib import Path

import pytest
from board_tests.suites import SettingsSuite

sys.path.insert(0, str(Path(__file__).resolve().parent))
from power_box_board import CATALOGUE

pytestmark = pytest.mark.ros


class TestSettings(SettingsSuite):
    name = "power_box"
    catalogue = CATALOGUE
