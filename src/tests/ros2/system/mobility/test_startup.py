"""Every expected node is up, lifecycle nodes are active and no process exited."""

import pytest
from rover_test_utils.system.graph_probe import GraphProbe

pytestmark = pytest.mark.rostest


def test_every_expected_node_is_up(observer, expected):
    assert GraphProbe(observer, expected).node_problems() == []


def test_lifecycle_nodes_are_active(observer, expected):
    assert GraphProbe(observer, expected).lifecycle_problems() == []


def test_no_process_exited(observer, expected, stack):
    GraphProbe(observer, expected).node_problems()  # first give the start its time
    assert stack.exit_problems() == [], stack.output()[-6000:]
