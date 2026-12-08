"""The readings of the fake boards arrive through the driver at their rate."""

import pytest
from rover_test_utils.system.flow_probe import FlowProbe

pytestmark = pytest.mark.rostest


def test_key_topics_flow(observer, expected):
    assert FlowProbe(observer, expected).problems() == []
