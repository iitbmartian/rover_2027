"""Every parameter of the drive stack is in a file, and the shared files repeat the code defaults.

A node keeps a safe default in code. The files are what an operator reads and changes, so a name
missing there, or a default that silently differs from the file, is an error.
"""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from rover_actuation.can_adapter_node import CanAdapterNode
from rover_actuation.fake_wheels_node import PARAMETERS as FAKE_WHEELS
from rover_actuation.gazebo_adapter_node import GazeboAdapterNode
from rover_actuation.mock_adapter_node import MockAdapterNode
from rover_actuation.unity_adapter_node import UnityAdapterNode
from rover_kinematics.swerve import SwerveLimits
from rover_mobility.core import TeleopCore
from rover_mobility.estop_node import EstopNode
from rover_mobility.joystick import TeleopJoy
from rover_mobility.swerve_kinematics_node import SwerveKinematicsNode
from rover_mobility.wheel_controller_node import WheelControllerNode
from rover_mobility.wheel_odometry_node import WheelOdometryNode
from rover_test_utils import changed_defaults, missing_parameters, yaml_parameters

pytestmark = pytest.mark.ros


def config(package, name):
    return Path(get_package_share_directory(package)) / "config" / name


MOBILITY = config("rover_mobility", "mobility.yaml")
ACTUATION = config("rover_actuation", "")
LIMITS = config("rover_description", "rover_limits.yaml")
TELEOP = config("rover_mobility", "teleop.yaml")


def merged(node_name, files):
    out = {}
    # the limits file is loaded first for every node, see mobility.launch.py
    for file in [LIMITS, *files]:
        out.update(yaml_parameters(file, node_name))
    return out


# node, files it is started with, the file that must equal the code defaults
CASES = [
    (SwerveKinematicsNode, [MOBILITY], MOBILITY),
    (WheelControllerNode, [MOBILITY], MOBILITY),
    (WheelOdometryNode, [MOBILITY], MOBILITY),
    (EstopNode, [MOBILITY], MOBILITY),
    (MockAdapterNode, [ACTUATION / "mock.yaml"], ACTUATION / "mock.yaml"),
    (GazeboAdapterNode, [ACTUATION / "gazebo_mobility.yaml"], None),
    (UnityAdapterNode, [ACTUATION / "unity.yaml"], ACTUATION / "unity.yaml"),
    (TeleopCore, [TELEOP], TELEOP),
    (TeleopJoy, [TELEOP], None),
]
# set by the window only, or an action asked for at run time
EXEMPT = ("key_release_debounce_ms", "zero_steer")


@pytest.mark.parametrize("make,files,same_as_code", CASES, ids=[c[0].__name__ for c in CASES])
def test_every_parameter_is_in_a_file(ros, make, files, same_as_code):
    node = make()
    try:
        params = merged(node.get_name(), files)
        # groups of settings (gains, motors, joints) are declared only when a file gives them
        assert missing_parameters(node, params, EXEMPT) == []
        # limits meant for other nodes
        if same_as_code is not None:
            assert changed_defaults(node, merged(node.get_name(), [same_as_code])) == {}
    finally:
        node.destroy_node()


def test_every_parameter_of_the_real_adapter_is_in_its_file(ros):
    node = CanAdapterNode(parameter_overrides=[Parameter("backend", value="dryrun")])
    try:
        params = merged("can_adapter", [config("rover_actuation", "real_drive.yaml")])
        missing = missing_parameters(node, params, EXEMPT)
        # joints.<joint>.* are optional per joint overrides
        assert [n for n in missing if not n.startswith("joints.")] == []
    finally:
        node.destroy_node()


def test_every_parameter_of_the_simulated_wheels_is_in_the_file():
    params = merged("elec_fake_wheels", [config("rover_actuation", "real_drive.yaml")])
    assert sorted(set(FAKE_WHEELS) - set(params)) == []


def test_the_code_defaults_equal_the_shared_limits():
    limits = yaml_parameters(LIMITS, "swerve_kinematics")
    defaults = vars(SwerveLimits())
    assert {name: defaults[name] for name in limits} == limits
