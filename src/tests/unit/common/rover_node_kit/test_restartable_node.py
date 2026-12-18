"""A node asked to stop is started again, a crashed one or one ended by a shutdown is not."""

from types import SimpleNamespace

import pytest
from launch.actions import ExecuteProcess, TimerAction
from rover_node_kit.launch.restartable_node import DELAY, RestartableNode

pytestmark = pytest.mark.unit


def ended(returncode, is_shutdown=False):
    """What the watch of a new node gives when its process ends so."""
    watch, _ = RestartableNode.actions(lambda: ExecuteProcess(cmd=["true"]))
    event = SimpleNamespace(returncode=returncode)
    context = SimpleNamespace(is_shutdown=is_shutdown, extend_locals=lambda _: None)
    return watch.event_handler.handle(event, context)


def test_a_clean_end_starts_the_node_again_after_the_delay():
    (timer,) = ended(0)
    assert isinstance(timer, TimerAction)
    assert timer.period == DELAY


@pytest.mark.parametrize(("returncode", "is_shutdown"), [(1, False), (-9, False), (0, True)])
def test_a_crash_or_a_shutdown_leaves_it_down(returncode, is_shutdown):
    assert ended(returncode, is_shutdown) is None
