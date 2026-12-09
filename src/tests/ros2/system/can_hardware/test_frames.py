"""The TF tree and the frame names in the data are the expected ones."""

from pathlib import Path

import pytest
from rover_test_utils.frames import FrameTree
from rover_test_utils.system.frame_probe import FrameProbe

pytestmark = pytest.mark.rostest


def test_the_frames_are_as_expected(observer, expected):
    types = {topic.name: topic.type for topic in expected.topics}
    tree = FrameTree.load(Path(__file__).parents[2] / "frames.yaml")
    assert FrameProbe(observer, expected, types, tree).problems() == []
