"""arm_boards: every value comes from configs/arm/boards.yaml, the lock and limit values change
while it runs, and the motor map and the ODrive numbers are read at the start only."""

from pathlib import Path

import pytest
from arm_boards_rig import ArmBoardsRig
from rclpy.parameter import Parameter
from rover_arm_control.boards.arm_boards_node import ArmBoardsNode
from rover_arm_control.settings import PackageFiles
from rover_test_utils import settle, wait_for
from test_arm_boards_chain import arm_boards, joint_control, unlock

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
        ("motors.wrist_l.motor", "motor2"),
        ("axes.shoulder.gear_ratio", 10.0),
        ("axes.shoulder.zero_offset_turns", 1.0),
        ("axes.shoulder.invert", True),
        ("odrive.velocity_mode", 5),
    ],
)
def test_the_map_the_gear_and_the_odrive_numbers_are_read_at_start_only(ros, name, value):
    node = arm_boards()
    try:
        result = node.set_parameters([Parameter(name, value=value)])[0]
        assert not result.successful and "only read at start" in result.reason
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "changes",
    [
        {"axes.elbow.max_position": -1.0, "axes.elbow.min_position": 0.0},
        {"timing.status_timeout": 0.0},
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


@pytest.mark.limit(90)
def test_a_velocity_limit_set_while_running_refuses_the_faster_command(ros):
    rig = ArmBoardsRig()
    nodes = (joint_control(), arm_boards())
    try:
        with ros.running(rig.probe, *nodes):
            rig.mode("joint")
            settle(1.0)
            unlock(rig)
            rig.jog = {"shoulder": 1.0}
            wait_for(lambda: rig.last("shoulder").input_velocity > 0.1, 10.0, "the velocity")
            assert (
                nodes[1]
                .set_parameters([Parameter("axes.shoulder.max_velocity", value=0.01)])[0]
                .successful
            )
            settle(0.5)
            count = len(rig.motions("shoulder"))
            settle(0.5)
            assert len(rig.motions("shoulder")) == count  # 0.03 rad/s is above the limit
    finally:
        for node in nodes:
            node.destroy_node()


def test_the_files_of_arm_boards_are_the_boards_file():
    assert [Path(p).name for p in PackageFiles().parameters("arm_boards")] == ["boards.yaml"]
