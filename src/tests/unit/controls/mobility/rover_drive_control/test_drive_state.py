"""The safety states of the drive and their reasons."""

import pytest
from rover_drive_control.loops.drive_state import REASONS, DriveStateMachine, StateInputs

pytestmark = pytest.mark.unit


def judge(estop=False, armed=True, alive=True, fresh=True, had=True, **machine):
    settings = {"estop_brake": True, "stale_brake": True, "remote": False, **machine}
    return DriveStateMachine(**settings).judge(StateInputs(estop, armed, alive, fresh, had))


@pytest.mark.parametrize(
    "inputs,state",
    [
        ({}, "running"),
        ({"armed": False}, "disarmed"),
        ({"alive": False}, "feedback_stale"),
        ({"fresh": False}, "braking_stale"),
        ({"fresh": False, "had": False}, "setpoints_stale"),
        ({"fresh": False, "remote": True}, "setpoints_stale"),
        ({"fresh": False, "stale_brake": False}, "setpoints_stale"),
        ({"estop": True}, "braking"),
        ({"estop": True, "armed": False}, "estop"),
        ({"estop": True, "alive": False}, "estop"),
        ({"estop": True, "estop_brake": False}, "estop"),
    ],
)
def test_the_state_follows_the_inputs(inputs, state):
    assert judge(**inputs) == state


def test_only_running_has_no_reason():
    assert [state for state, reason in REASONS.items() if not reason] == ["running"]
