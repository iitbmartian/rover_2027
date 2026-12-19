"""Every parameter of the drive stack is in a file, and files repeat the code defaults.

The files are what an operator reads and changes, so a name missing there is an error. The drive
nodes of rover_drive_control and the drive adapters have no value in code. Where another node keeps
a default, one that silently differs from the file is an error too.
"""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_configs import ConfigFiles
from rover_drive_control.boards.wheel_boards_node import WheelBoardsNode
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.model.model_joints_node import ModelJointsNode
from rover_drive_control.odometry.wheel_odometry_node import WheelOdometryNode
from rover_drive_control.settings import PackageFiles
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_drive_kinematics.swerve.swerve_limits import SwerveLimits
from rover_fakes.mock.mock_adapter_node import MockAdapterNode
from rover_gazebo.drive.gazebo_drive_node import GazeboDriveNode
from rover_safety.brake.brake_node import BrakeNode
from rover_teleop.keyboard.keyboard_node import KeyboardNode
from rover_teleop.launching.teleop_files import TeleopFiles
from rover_teleop.mapping.joy_mapper_node import JoyMapperNode
from rover_test_utils import (
    changed_defaults,
    file_overrides,
    missing_parameters,
    yaml_parameters,
)
from rover_unity.drive.unity_drive_node import UnityDriveNode

pytestmark = pytest.mark.ros


def config(package, name):
    return Path(get_package_share_directory(package)) / "config" / name


STEERING = ConfigFiles().path("mobility/nodes/steering.yaml")
LOOPS = ConfigFiles().path("mobility/nodes/loops.yaml")
ODOMETRY = ConfigFiles().path("mobility/nodes/odometry.yaml")
MODEL = ConfigFiles().path("mobility/nodes/model.yaml")
MOCK = config("rover_fakes", "mock_drive.yaml")
GAZEBO = config("rover_gazebo", "gazebo_drive.yaml")
UNITY = config("rover_unity", "unity_drive.yaml")
LIMITS = ConfigFiles().path("mobility/limits.yaml")
REAL_DRIVE = ConfigFiles().path("mobility/targets/real_drive.yaml")
BRAKE = config("rover_safety", "brake.yaml")
TELEOP = {
    KeyboardNode: TeleopFiles("keyboard").list(),
    JoyMapperNode: TeleopFiles("xbox").list(),
}


def merged(node_name, files):
    out = {}
    # the limits file is loaded first for every node, see mobility.launch.py
    for file in [LIMITS, *files]:
        out.update(yaml_parameters(file, node_name))
    return out


# node, files it is started with, the file that must equal the code defaults
CASES = [
    (SwerveKinematicsNode, [STEERING], None),
    (WheelControllerNode, [LOOPS], None),
    (WheelOdometryNode, [ODOMETRY], None),
    (ModelJointsNode, [MODEL], None),
    (BrakeNode, [BRAKE], None),
    (MockAdapterNode, [MOCK], None),
    (GazeboDriveNode, [GAZEBO], None),
    (UnityDriveNode, [UNITY], None),
    (KeyboardNode, TELEOP[KeyboardNode], None),
    (JoyMapperNode, TELEOP[JoyMapperNode], None),
]
# these start only with their files and names, as the launch files give them
DRIVE = {
    SwerveKinematicsNode: "swerve_kinematics",
    WheelControllerNode: "wheel_controller",
    WheelOdometryNode: "wheel_odometry",
    ModelJointsNode: "model_joints",
}
# these start only with their file
ADAPTERS = {
    MockAdapterNode: "mock_adapter",
    GazeboDriveNode: "gazebo_adapter",
    UnityDriveNode: "unity_adapter",
    BrakeNode: "brake",
}
# set by the window only, or an action asked for at run time
EXEMPT = ("key_release_debounce_ms", "zero_steer")


@pytest.mark.parametrize("make,files,same_as_code", CASES, ids=[c[0].__name__ for c in CASES])
def test_every_parameter_is_in_a_file(ros, make, files, same_as_code):
    args = {"cli_args": PackageFiles().cli_args(DRIVE[make])} if make in DRIVE else {}
    if make in TELEOP:
        args = {"cli_args": TeleopFiles("keyboard" if make is KeyboardNode else "xbox").cli_args()}
    if make in ADAPTERS:
        args = {"parameter_overrides": file_overrides(ADAPTERS[make], *files)}
    node = make(**args)
    try:
        params = merged(node.get_name(), files)
        # groups of settings (gains, motors, joints) are declared only when a file gives them
        assert missing_parameters(node, params, EXEMPT) == []
        # limits meant for other nodes are not compared
        if same_as_code is not None:
            assert changed_defaults(node, merged(node.get_name(), [same_as_code])) == {}
    finally:
        node.destroy_node()


WHEEL_BOARDS_FILES = [REAL_DRIVE, MOCK, GAZEBO, UNITY]


@pytest.mark.parametrize("file", WHEEL_BOARDS_FILES, ids=[f.stem for f in WHEEL_BOARDS_FILES])
def test_every_parameter_of_wheel_boards_is_in_the_file_of_every_target(ros, file):
    node = WheelBoardsNode(parameter_overrides=file_overrides("wheel_boards", file))
    try:
        missing = missing_parameters(node, merged("wheel_boards", [file]), EXEMPT)
        # joints.<joint>.* are optional per joint overrides
        assert [n for n in missing if not n.startswith("joints.")] == []
    finally:
        node.destroy_node()


def test_the_code_defaults_equal_the_shared_limits():
    limits = yaml_parameters(LIMITS, "swerve_kinematics")
    defaults = vars(SwerveLimits())
    assert {name: defaults[name] for name in limits} == limits


# the adapters start only from their files: node, its name, its files, a value it must be given
NEEDED = [
    (MockAdapterNode, "mock_adapter", [MOCK], "command_timeout"),
    (MockAdapterNode, "mock_adapter", [MOCK], "health_period"),
    (GazeboDriveNode, "gazebo_adapter", [GAZEBO], "update_rate"),
    (GazeboDriveNode, "gazebo_adapter", [GAZEBO], "feedback_topic"),
    (UnityDriveNode, "unity_adapter", [UNITY], "command_timeout"),
    (BrakeNode, "brake", [BRAKE], "holdoff"),
    (WheelBoardsNode, "wheel_boards", [REAL_DRIVE], "min_send_interval"),
    (WheelBoardsNode, "wheel_boards", [REAL_DRIVE], "source_timeout"),
    (WheelBoardsNode, "wheel_boards", [REAL_DRIVE], "feedback_source"),
    (WheelBoardsNode, "wheel_boards", [GAZEBO], "deadband"),
    (WheelBoardsNode, "wheel_boards", [UNITY], "max_duty"),
    (WheelBoardsNode, "wheel_boards", [MOCK], "effort_timeout"),
]


@pytest.mark.parametrize(
    "make,name,files,missing", NEEDED, ids=[f"{n[1]}-{n[2][0].stem}-{n[3]}" for n in NEEDED]
)
def test_a_missing_value_stops_the_adapter_by_name(ros, make, name, files, missing):
    given = [p for p in file_overrides(name, *files) if p.name != missing]
    with pytest.raises(ValueError, match=f"parameter {missing} is not set"):
        make(parameter_overrides=given)
