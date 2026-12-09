"""The e-stop client sends a stop again until it is answered, and a release never again."""

import pytest
from rover_node_kit.safety.estop_client import EstopClient
from test_service_call import Answer, FakeNode

pytestmark = pytest.mark.unit


class TickingNode(FakeNode):
    """A fake node whose timers a test fires by hand."""

    def __init__(self):
        super().__init__()
        self.timers = []

    def create_timer(self, period, callback, clock=None):
        self.timers.append(callback)

    def tick(self):
        for callback in self.timers:
            callback()


def make():
    node, seen = TickingNode(), []
    client = EstopClient(node, 0.02, on_unsent=seen.append)
    return node, client, seen


def test_a_stop_with_the_service_down_is_unsent_and_says_so_once():
    node, client, seen = make()
    node.client.ready = False
    client.stop()
    node.tick()
    node.tick()
    assert client.stop_unsent and seen == [True]
    assert node.client.futures == []
    assert [text for _, text in node.log.lines] == [
        "e-stop stop: no answer: safety/estop_request is not available"
    ]  # the retries are quiet


def test_the_stop_goes_out_on_the_first_tick_after_the_service_is_up():
    node, client, seen = make()
    node.client.ready = False
    client.stop()
    node.client.ready = True
    node.tick()
    assert len(node.client.futures) == 1 and not client.stop_unsent
    assert seen == [True, False]


def test_a_stop_in_flight_is_not_sent_twice_and_ends_when_answered():
    node, client, _ = make()
    client.stop()
    node.tick()
    node.tick()
    assert len(node.client.futures) == 1
    node.client.futures[0].finish(Answer(True, "stopped"))
    node.tick()
    assert len(node.client.futures) == 1 and not client.stop_unsent


def test_a_service_that_dies_before_it_answers_makes_the_stop_unsent_again():
    node, client, seen = make()
    client.stop()
    node.client.futures[0].finish(error=RuntimeError("gone"))
    assert client.stop_unsent and seen == [True]
    node.tick()
    assert len(node.client.futures) == 2


def test_the_stop_showing_on_the_state_topic_ends_the_retries():
    node, client, _ = make()
    node.client.ready = False
    client.stop()
    client.stopped()
    node.client.ready = True
    node.tick()
    assert node.client.futures == [] and not client.stop_unsent


def test_a_release_is_sent_once_and_never_retried():
    node, client, _ = make()
    node.client.ready = False
    client.release()
    node.client.ready = True
    node.tick()
    node.tick()
    assert node.client.futures == [] and not client.stop_unsent


def test_a_release_ends_the_wait_of_a_stop_that_was_not_sent():
    node, client, seen = make()
    node.client.ready = False
    client.stop()
    node.client.ready = True
    client.release()
    node.tick()
    assert not client.stop_unsent and seen == [True, False]
    assert len(node.client.futures) == 1  # the release only, not the old stop
