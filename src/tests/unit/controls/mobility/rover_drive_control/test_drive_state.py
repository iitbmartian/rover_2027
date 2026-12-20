"""The safety states of the drive and their reasons."""

import pytest
from rover_drive_control.loops.drive_state import (
    ACTIVE_STATES,
    REASONS,
    DriveStateMachine,
    StateInputs,
)

pytestmark = pytest.mark.unit


def judge(brake=False, feedback=True, waiting=False, fresh=True, had=True, **machine):
    settings = {"brake_hold": True, "stale_brake": True, "remote": False, **machine}
    return DriveStateMachine(**settings).judge(StateInputs(brake, feedback, waiting, fresh, had))


@pytest.mark.parametrize(
    "inputs,state",
    [
        ({}, "running"),
        ({"feedback": False}, "feedback_stale"),
        ({"feedback": False, "fresh": False}, "feedback_stale"),
        ({"waiting": True}, "feedback_stale"),
        ({"fresh": False}, "braking_stale"),
        ({"fresh": False, "had": False}, "setpoints_stale"),
        ({"fresh": False, "remote": True}, "setpoints_stale"),
        ({"fresh": False, "stale_brake": False}, "setpoints_stale"),
        ({"brake": True}, "braking"),
        ({"brake": True, "feedback": False}, "brake_cut"),
        ({"brake": True, "waiting": True}, "braking"),
        ({"brake": True, "brake_hold": False}, "brake_cut"),
        ({"brake": True, "fresh": False}, "braking"),
    ],
)
def test_the_state_follows_the_inputs(inputs, state):
    assert judge(**inputs) == state


def test_the_drive_runs_again_when_joint_states_return():
    machine = DriveStateMachine(brake_hold=True, stale_brake=True, remote=False)
    lost = machine.judge(
        StateInputs(brake=False, feedback=False, waiting=False, fresh=True, had_setpoints=True)
    )
    back = machine.judge(
        StateInputs(brake=False, feedback=True, waiting=False, fresh=True, had_setpoints=True)
    )
    assert (lost, back) == ("feedback_stale", "running")


def test_only_running_has_no_reason():
    assert [state for state, reason in REASONS.items() if not reason] == ["running"]


def test_there_is_no_disarmed_state():
    assert set(REASONS) == {
        "init",
        "running",
        "brake_cut",
        "braking",
        "braking_stale",
        "feedback_stale",
        "setpoints_stale",
    }
    assert "running" in ACTIVE_STATES and "feedback_stale" not in ACTIVE_STATES
