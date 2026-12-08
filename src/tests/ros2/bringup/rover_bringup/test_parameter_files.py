"""Every parameter of the drive stack is in a file, and the shared files repeat the code defaults.

A node keeps a safe default in code. The files are what an operator reads and changes, so a name
missing there, or a default that silently differs from the file, is an error.
"""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from rover_actuators.drive_actuator_node import DriveActuatorNode
from rover_actuators.fake_wheels_node import PARAMETERS as FAKE_WHEELS
from rover_actuators.gazebo_adapter_node import GazeboAdapterNode
from rover_actuators.mock_adapter_node import MockAdapterNode
from rover_actuators.unity_adapter_node import UnityAdapterNode
from rover_drive_control.steering.swerve_kinematics_node import SwerveKinematicsNode
from rover_drive_control.loops.wheel_controller_node import WheelControllerNode
from rover_drive_control.odometry.wheel_odometry_node import WheelOdometryNode
from rover_drive_kinematics.swerve.swerve_limits import SwerveLimits
from rover_safety.estop.estop_node import EstopNode
from rover_sensors.drive_sensor_node import DriveSensorNode
from rover_teleop.keyboard.keyboard_node import KeyboardNode
from rover_teleop.mapping.joy_mapper_node import JoyMapperNode
from rover_test_utils import changed_defaults, missing_parameters, yaml_parameters

pytestmark = pytest.mark.ros


def config(package, name):
    return Path(get_package_share_directory(package)) / "config" / name


MOBILITY = config("rover_drive_control", "mobility.yaml")
ACTUATION = config("rover_actuators", "")
LIMITS = config("rover_description", "rover_limits.yaml")
# the topic names of the CAN side, loaded beside real_drive.yaml
CAN_TOPICS = config("rover_can", "can_topics.yaml")
# the sensor numbers of the real adapter and the fake wheels are in rover_motors.yaml
ENCODER_NAMES = {
    "steer.mag_counts_per_rev",
    "steer.quad_counts_per_rev",
    "steer.imu_scale",
    "drive.ticks_per_rev",
    "mag_counts_per_rev",
    "quad_counts_per_rev",
    "imu_scale",
    "ticks_per_rev",
}
ESTOP = config("rover_safety", "estop.yaml")
TELEOP = [
    config("rover_teleop", name)
    for name in (
        "names.yaml",
        "contexts/drive.yaml",
        "devices/xbox.yaml",
        "devices/keyboard.yaml",
    )
]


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
    (EstopNode, [ESTOP], ESTOP),
    (MockAdapterNode, [ACTUATION / "mock.yaml"], ACTUATION / "mock.yaml"),
    (GazeboAdapterNode, [ACTUATION / "gazebo_mobility.yaml"], ACTUATION / "gazebo_mobility.yaml"),
    (UnityAdapterNode, [ACTUATION / "unity.yaml"], ACTUATION / "unity.yaml"),
    (KeyboardNode, TELEOP, None),
    (JoyMapperNode, TELEOP, None),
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


# the two halves of the real adapter: node, the package of its real_drive.yaml and directions.yaml
REAL = [(DriveActuatorNode, "rover_actuators"), (DriveSensorNode, "rover_sensors")]


def real_node(make, package):
    node = make(parameter_overrides=[Parameter("backend", value="dryrun")])
    files = [config(package, name) for name in ("real_drive.yaml", "directions.yaml")]
    return node, merged(node.get_name(), [CAN_TOPICS, *files])


@pytest.mark.parametrize("make,package", REAL, ids=[r[0].__name__ for r in REAL])
def test_every_parameter_of_the_real_adapter_is_in_its_file(ros, make, package):
    node, params = real_node(make, package)
    try:
        missing = missing_parameters(node, params, EXEMPT)
        # joints.<joint>.* are optional per joint overrides
        assert [n for n in missing if not n.startswith("joints.") and n not in ENCODER_NAMES] == []
    finally:
        node.destroy_node()


def test_every_parameter_of_the_simulated_wheels_is_in_the_file():
    params = merged("elec_fake_wheels", [config("rover_actuators", "real_drive.yaml")])
    # the motors, plants and sensors are in rover_motors.yaml
    wanted = {n for n in FAKE_WHEELS if n not in ENCODER_NAMES and "_motor." not in n}
    wanted = {n for n in wanted if "_plant." not in n}
    assert sorted(wanted - set(params)) == []


def test_the_code_defaults_equal_the_shared_limits():
    limits = yaml_parameters(LIMITS, "swerve_kinematics")
    defaults = vars(SwerveLimits())
    assert {name: defaults[name] for name in limits} == limits


# the test starts the node with the dry run backend, the file says elec
@pytest.mark.parametrize("make,package", REAL, ids=[r[0].__name__ for r in REAL])
def test_the_real_adapter_defaults_equal_its_file(ros, make, package):
    node, params = real_node(make, package)
    try:
        changed = set(changed_defaults(node, params))
        assert changed <= {"backend"}, changed_defaults(node, params)
    finally:
        node.destroy_node()
