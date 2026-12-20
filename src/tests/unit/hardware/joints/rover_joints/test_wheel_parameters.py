"""The checks of the live parameters of wheel_joints."""

import pytest
from rover_joints.wheels.parameters.wheel_parameters import WheelParameterTable
from rover_node_kit.node.live_changes import LIVE, RESTART

pytestmark = pytest.mark.unit


def table():
    return WheelParameterTable.build()


def test_the_duty_values_and_the_calibration_change_at_once_and_the_wiring_restarts():
    rows = table().rows
    assert rows["max_duty"][0] == LIVE and rows["steer.gear_ratio"][0] == LIVE
    assert rows["joints.fl_drive.gear_ratio"][0] == LIVE
    assert rows["steer.board_motor"][0] == RESTART and rows["topics.state"][0] == RESTART
    assert rows["joints.fl_steer.read_sign"][0] == RESTART


@pytest.mark.parametrize(
    "values",
    [
        {"max_duty": 0.5, "deadband": 0.5},
        {"start_effort": 0.01, "stop_effort": 0.02},
        {"steer.board_motor": "motor1", "drive.board_motor": "motor1"},
        {
            "update_rate": 100.0,
            "min_send_interval": 0.02,
            "repeat_after": 0.05,
            "effort_timeout": 0.5,
        },
    ],
)
def test_values_that_do_not_fit_together_are_refused(values):
    assert WheelParameterTable.problem(values)


def test_values_that_fit_are_accepted():
    values = {
        "max_duty": 1.0, "deadband": 0.0, "start_effort": 0.002, "stop_effort": 0.001,
        "steer.board_motor": "motor1", "drive.board_motor": "motor2",
        "update_rate": 100.0, "min_send_interval": 0.005, "repeat_after": 0.02,
        "effort_timeout": 0.5,
    }  # fmt: skip
    assert WheelParameterTable.problem(values) == ""


def test_a_gear_ratio_of_zero_or_less_is_refused():
    check = table().rows["drive.gear_ratio"][1]
    assert check(0.0) and check(-1.0) and not check(377.22)
