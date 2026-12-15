"""The one sensor program refusing a class it does not read."""

import pytest
from board_node import BoardNode
from rover_test_utils import NodeProcess

pytestmark = pytest.mark.ros


@pytest.mark.limit(30)
def test_an_unknown_class_is_refused_by_name(ros):
    with NodeProcess(BoardNode("shoulder").argv(**{"class": "propeller"})) as node:
        assert node.wait_exit(15.0) not in (None, 0), node.output()
        assert "class is propeller" in node.output(), node.output()
