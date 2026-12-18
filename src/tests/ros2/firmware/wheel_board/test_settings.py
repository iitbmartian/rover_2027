"""wheel_board: header, board.yaml and configs/ agree."""

import pytest
from board_tests.suites import SettingsSuite

pytestmark = pytest.mark.ros


class TestSettings(SettingsSuite):
    name = "wheel_board"
