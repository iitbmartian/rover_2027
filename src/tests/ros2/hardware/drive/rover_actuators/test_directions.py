"""Every setting of rover_actuators config/directions.yaml is flipped here and what is sent has to
turn with it. The file as it is sends the bytes the nodes sent before it existed."""

import struct
import time
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from rclpy.parameter import Parameter
from rover_actuators.drive_actuator_node import DriveActuatorNode
from rover_drive_adapter.joints.joint_names import JOINTS
from rover_msgs.msg import (
    ArmCommand,
    BaseCommand,
    CanFrame,
    GripperCommand,
    OdriveStatus,
    WristCommand,
)
from rover_test_utils import NodeProcess, Probe, settle, wait_for, yaml_parameters

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_actuators"))
DIRECTIONS = SHARE / "config" / "directions.yaml"
ARM = full(SHARE / "config" / "arm.yaml")
COMMAND, INPUT_POS = 18, 12


def leaves(node):
    """{parameter: value} of one block of directions.yaml."""
    return yaml_parameters(DIRECTIONS, node)


def argv(node, files, params):
    program = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    out = [str(program / f"{node}_node"), "--ros-args"]
    for path in files:
        out += ["--params-file", str(path)]
    for name, value in params.items():
        out += ["-p", f"{name}:={str(value).lower() if isinstance(value, bool) else value}"]
    return out


# board -> command, the data bytes it gave before directions.yaml existed
BOARDS = {
    "wrist": (WristCommand(vel_l=1.0, vel_r=-0.5), [1, 255, 0, 128]),
    "base": (BaseCommand(velocity=-1.0, velocity_2=0.4), [0, 255, 1, 102]),
    "gripper": (GripperCommand(motor=0.5, servo=0.5), [128, 191, 0]),
}
# (board, setting) -> the data bytes with that one setting flipped
FLIPPED = {
    ("wrist", "vel_l.invert"): [0, 255, 0, 128],
    ("wrist", "vel_r.invert"): [1, 255, 1, 128],
    ("wrist", "swap_motors"): [0, 128, 1, 255],
    ("base", "velocity.invert"): [1, 255, 1, 102],
    ("base", "velocity_2.invert"): [0, 255, 0, 102],
    ("base", "swap_motors"): [1, 102, 0, 255],
    ("gripper", "motor.invert"): [128, 191, 1],
    ("gripper", "servo.invert"): [128, 64, 0],
}
AXES = ("shoulder.invert", "elbow.invert")


def first_command(ros, board, files, params):
    command = BOARDS[board][0]
    probe = Probe(f"{board}_directions")
    probe.listen(f"can/{board}/tx", CanFrame, 1000)
    publisher = probe.create_publisher(type(command), f"{board}_commands", 10)

    def sent():
        return [m for m in probe.messages(f"can/{board}/tx") if m.type == COMMAND]

    with ros.running(probe), NodeProcess(argv(f"{board}_actuator", files, params)):
        wait_for(publisher.get_subscription_count, 10.0, "the actuator")
        wait_for(lambda: probe.count_publishers(f"can/{board}/tx"), 10.0, "tx")
        publisher.publish(command)  # refused, starts the pause
        settle(1.0)  # the next command comes after a pause, so it goes through
        publisher.publish(command)
        wait_for(sent, 10.0, "a command")
        return list(sent()[0].data[: sent()[0].length])


@pytest.mark.limit(40)
@pytest.mark.parametrize("board", BOARDS)
@pytest.mark.parametrize("file", [True, False], ids=["with the file", "code defaults"])
def test_the_file_as_it_is_changes_no_byte(ros, board, file):
    files = [ARM, DIRECTIONS] if file else [ARM]
    assert first_command(ros, board, files, {}) == BOARDS[board][1]


@pytest.mark.limit(40)
@pytest.mark.parametrize("board,setting", FLIPPED)
def test_a_flipped_setting_flips_the_bytes(ros, board, setting):
    value = not leaves(f"{board}_actuator")[setting]
    got = first_command(ros, board, [ARM, DIRECTIONS], {setting: value})
    assert got == FLIPPED[board, setting]


def positions(ros, params):
    """Motor turns sent to [shoulder, elbow] for 1 rad at both joints."""
    probe = Probe("odrive_directions")
    for name in ("shoulder", "elbow"):
        probe.listen(f"can/{name}/tx", CanFrame, 1000)
    status = probe.create_publisher(OdriveStatus, "odrive_status", 100)
    commands = probe.create_publisher(ArmCommand, "arm_position_commands", 10)

    def ready():
        for name in ("shoulder", "elbow"):
            msg = OdriveStatus(axis=name, axis_state=8, ready=True)
            msg.header.stamp = probe.get_clock().now().to_msg()
            status.publish(msg)

    def sent(name):
        return [m for m in probe.messages(f"can/{name}/tx") if m.type == INPUT_POS]

    probe.create_timer(0.1, ready)
    with ros.running(probe), NodeProcess(argv("odrive_actuator", [ARM, DIRECTIONS], params)):
        wait_for(status.get_subscription_count, 10.0, "the actuator")
        wait_for(commands.get_subscription_count, 10.0, "the actuator")
        commands.publish(ArmCommand(pos_vel=True, pos1=1.0, pos2=1.0))  # refused, starts the pause
        settle(1.0)  # the next command comes after a pause, so it goes through

        def commanded():
            commands.publish(ArmCommand(pos_vel=True, pos1=1.0, pos2=1.0))
            time.sleep(0.05)
            return sent("shoulder") and sent("elbow")

        wait_for(commanded, 15.0, "a position of both axes")
        return [struct.unpack("<f", bytes(sent(n)[0].data[:4]))[0] for n in ("shoulder", "elbow")]


@pytest.mark.limit(60)
@pytest.mark.parametrize("setting", [None, *AXES])
def test_an_odrive_axis_is_turned_by_its_invert(ros, setting):
    turns = [100.0 / (2 * 3.141592653589793), 50.0 / (2 * 3.141592653589793)]
    expected = [-t if axis == setting else t for axis, t in zip(AXES, turns, strict=True)]
    params = {setting: True} if setting else {}
    assert positions(ros, params) == pytest.approx(expected, rel=1e-6)


def drive_node(**changed):
    values = {**leaves("drive_actuator"), **changed, "backend": "dryrun"}
    return DriveActuatorNode(parameter_overrides=[Parameter(n, value=v) for n, v in values.items()])


def directions_sent(node):
    """The direction of every joint in a command of 0.5 on all of them."""
    drive, _, steer, _ = node.commands(dict.fromkeys(JOINTS, 0.5))
    rows = {f"{w}_drive": d for w, d in zip(node.order, drive, strict=True)}
    rows.update({f"{w}_steer": d for w, d in zip(node.order, steer, strict=True)})
    return rows


@pytest.mark.parametrize("joint", JOINTS)
def test_a_drive_motor_is_turned_by_its_invert(ros, joint):
    node = drive_node(**{f"joints.{joint}.invert": True})
    try:
        assert directions_sent(node) == {j: j != joint for j in JOINTS}
    finally:
        node.destroy_node()


def test_every_setting_of_the_file_is_flipped_here():
    blocks = yaml.safe_load(DIRECTIONS.read_text())
    found = {(block, name) for block in blocks for name in leaves(block)}
    tested = {(f"{board}_actuator", setting) for board, setting in FLIPPED}
    tested |= {("odrive_actuator", axis) for axis in AXES}
    tested |= {("drive_actuator", f"joints.{joint}.invert") for joint in JOINTS}
    assert found == tested


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    "node,params,word",
    [
        ("wrist_actuator", {"command.vel_l.positive_direction": 1}, "is gone"),
        ("base_actuator", {"command.velocity.positive_direction": 1}, "is gone"),
        ("gripper_actuator", {"command.motor.positive_direction": 0}, "is gone"),
        (
            "gripper_actuator",
            {"command.servo.min_value": 200, "command.servo.max_value": 20},
            "servo.invert",
        ),
        ("odrive_actuator", {"directions": "[1.0, -1.0]"}, "is gone"),
    ],
)
def test_an_old_setting_stops_the_node(ros, node, params, word):
    with NodeProcess(argv(node, [ARM], params)) as process:
        assert process.wait_exit(15.0) not in (None, 0), process.output()
        assert word in process.output(), process.output()


def test_the_old_sign_of_a_drive_motor_is_refused(ros):
    with pytest.raises(ValueError, match="invert"):
        drive_node(**{"joints.fl_drive.cmd_sign": -1.0})


def test_a_joint_that_does_not_exist_is_refused(ros):
    with pytest.raises(ValueError, match="fl_stear"):
        drive_node(**{"joints.fl_stear.invert": True})
