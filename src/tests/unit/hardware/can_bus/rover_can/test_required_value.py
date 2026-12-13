"""RequiredValue stops a command line tool with the parameter and the file that should hold it."""

import pytest
from rover_can_supervisor.required_value import RequiredValue

pytestmark = pytest.mark.unit

BLOCKS = {"node": {"ros__parameters": {"wait": 4.0}}}


def test_a_value_that_is_there_is_returned():
    assert RequiredValue.of(BLOCKS, "node", "wait", "supervisor.yaml") == 4.0


@pytest.mark.parametrize(("node", "name"), [("node", "answer"), ("other", "wait")])
def test_a_missing_value_stops_with_its_name_and_its_file(node, name):
    with pytest.raises(SystemExit) as stop:
        RequiredValue.of(BLOCKS, node, name, "supervisor.yaml")
    assert f"parameter {name} is not set; it belongs in configs/can/supervisor.yaml" in str(
        stop.value
    )
