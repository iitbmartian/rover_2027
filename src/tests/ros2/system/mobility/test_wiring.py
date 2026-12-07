"""Publishers, subscribers, services and actions are connected as expected."""

import pytest
from rover_test_utils.system.graph_probe import GraphProbe

pytestmark = pytest.mark.rostest


def test_the_graph_is_wired_as_expected(observer, expected):
    assert GraphProbe(observer, expected).wiring_problems() == []
