"""arm_boards: every value comes from configs/arm/boards.yaml, the lock values change while it
runs, and the motor map restarts the node (test_arm_live_parameters)."""

from pathlib import Path

import pytest
from rclpy.parameter import Parameter
from rover_arm_control.boards.arm_boards_node import ArmBoardsNode
from rover_arm_control.settings import PackageFiles
from test_arm_boards_chain import arm_boards

pytestmark = pytest.mark.ros


def test_a_missing_value_stops_the_node_by_name_and_file(ros):
    with pytest.raises(
        ValueError, match="motors.wrist_l.board is not set: pass configs/arm/boards"
    ):
        ArmBoardsNode()


@pytest.mark.parametrize(
    "name,value",
    [
        ("motors.wrist_l.sign", -1.0),
        ("motors.wrist_l.board", "wrist2"),
        ("servos.gripper_servo.invert", True),
    ],
)
def test_the_map_restarts_the_node_when_changed(ros, name, value):
    node = arm_boards()
    try:
        assert node.set_parameters([Parameter(name, value=value)])[0].successful
        assert node.live is not None
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "changes",
    [
        {"timing.status_period": 0.0},
        {"lock.max_command_age": -1.0},
    ],
)
def test_a_value_that_would_break_the_node_is_refused(ros, changes):
    node = arm_boards()
    try:
        results = [node.set_parameters([Parameter(k, value=v)])[0] for k, v in changes.items()]
        assert not all(r.successful for r in results)
    finally:
        node.destroy_node()


def test_the_files_of_arm_boards_are_the_boards_file():
    assert [Path(p).name for p in PackageFiles().parameters("arm_boards")] == ["boards.yaml"]
