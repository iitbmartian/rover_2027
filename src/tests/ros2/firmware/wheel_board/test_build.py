"""wheel_board: the project compiles for fl."""

import pytest
from board_tests.suites import BuildSuite

pytestmark = pytest.mark.ros


class TestBuild(BuildSuite):
    name = "wheel_board"
