"""wheel_board: the frames match the ROS codec both ways."""

import pytest
from board_tests.suites import FramesSuite

pytestmark = pytest.mark.ros


class TestFrames(FramesSuite):
    name = "wheel_board"
