"""Stop flag and the parameter check, alone."""

import math

import pytest
from rover_node_kit.node.parameters import NodeParameters
from rover_node_kit.node.qos import LATCHED, STATE_SUB
from rover_node_kit.node.runner import StopFlag

pytestmark = pytest.mark.unit


def test_the_stop_flag_starts_clear_and_stays_set():
    flag = StopFlag()
    assert not flag.is_set()
    flag.set()
    flag.set()
    assert flag.is_set()


@pytest.mark.parametrize(
    ("value", "signed", "positive", "bad"),
    [
        (-1.0, (), (), True),
        (-1.0, ("x",), (), False),
        (0.0, (), ("x",), True),
        (math.inf, ("x",), (), True),
        (True, (), ("x",), False),
        ("text", (), (), False),
    ],
)
def test_problem_names_what_breaks_a_node(value, signed, positive, bad):
    assert (NodeParameters.problem("x", value, signed, positive) is not None) == bad


def test_latched_and_state_reader_share_reliability():
    assert LATCHED.reliability == STATE_SUB.reliability and LATCHED.depth == STATE_SUB.depth == 1
