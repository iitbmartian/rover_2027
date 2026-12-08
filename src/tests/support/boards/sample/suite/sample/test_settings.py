import sys
from pathlib import Path

import pytest
from board_tests.suites import SettingsSuite

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sample_board import CATALOGUE  # noqa: E402

pytestmark = pytest.mark.ros


class TestSettings(SettingsSuite):
    name = "sample"
    catalogue = CATALOGUE
