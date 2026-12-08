"""The TF tree and the frame names in the data are the expected ones."""

import pytest
from rover_test_utils.system.frame_probe import FrameProbe

pytestmark = pytest.mark.rostest


def test_the_frames_are_as_expected(observer, expected):
    types = {topic.name: topic.type for topic in expected.topics}
    assert FrameProbe(observer, expected, types).problems() == []
