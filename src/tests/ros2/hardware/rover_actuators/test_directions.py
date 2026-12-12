"""Every setting of rover_actuators config/directions.yaml is flipped here and what is sent has to
turn with it. The file as it is sends the bytes the nodes sent before it existed."""

import struct
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from board_node import BoardNode
from configs_values import full
from rover_msgs.msg import BaseCommand, CanFrame, GripperCommand, WristCommand
from rover_test_utils import NodeProcess, Probe, settle, wait_for, yaml_parameters
from test_odrive_node import Arm, values
from test_odrive_node import node as odrive_node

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
    out = [str(program / "board_actuator_node"), "--ros-args", "-r", f"__node:={node}"]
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
# the four wheel boards run one class: test_wheel.py flips each of these on fr
WHEELS = ("fr", "fl", "br", "bl")
WHEEL_SETTINGS = ("drive.invert", "steer.invert")
# arm.yaml has pause_as_zero off; these tests unlock each board with a pause instead of a zero
PAUSE = {"pause_as_zero": 0.5}


def first_command(ros, board, files, params):
    command = BOARDS[board][0]
    probe = Probe(f"{board}_directions")
    probe.listen(f"can/{board}/tx", CanFrame, 1000)
    publisher = probe.create_publisher(type(command), f"{board}_commands", 10)

    def sent():
        return [m for m in probe.messages(f"can/{board}/tx") if m.type == COMMAND]

    with ros.running(probe), NodeProcess(argv(f"{board}_actuator", files, PAUSE | params)):
        wait_for(publisher.get_subscription_count, 10.0, "the actuator")
        wait_for(lambda: probe.count_publishers(f"can/{board}/tx"), 10.0, "tx")

        def commanded():
            # A command is lost when it leaves before the actuator is matched with this
            # publisher, and so is its frame when this listener is not yet matched with the
            # actuator. So it goes again until a frame is seen, a pause longer than pause_as_zero
            # apart: the first is refused and starts the pause, the next goes through.
            if sent():
                return True
            publisher.publish(command)
            return False

        wait_for(commanded, 20.0, "a command", interval=0.7)
        return list(sent()[0].data[: sent()[0].length])


@pytest.mark.limit(40)
@pytest.mark.parametrize("board", BOARDS)
def test_the_file_as_it_is_changes_no_byte(ros, board):
    assert first_command(ros, board, [ARM, DIRECTIONS], {}) == BOARDS[board][1]


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    "node,setting",
    [
        ("wrist_actuator", "vel_l.invert"),
        ("base_actuator", "velocity.invert"),
        ("gripper_actuator", "motor.invert"),
        ("shoulder_actuator", "shoulder.invert"),
    ],
)
def test_a_node_without_its_directions_stops_and_names_the_first(ros, node, setting):
    """No direction has a default in the code: the file that sets them is part of the start."""
    if node == "shoulder_actuator":
        files = [BoardNode(node, "arm.yaml", "odrive_actuator", values("shoulder")).file()]
    else:
        files = [ARM]
    with NodeProcess(argv(node, files, {})) as process:
        assert process.wait_exit(15.0) not in (None, 0), process.output()
        assert f"parameter {setting} is unset" in process.output(), process.output()


@pytest.mark.limit(40)
@pytest.mark.parametrize("board,setting", FLIPPED)
def test_a_flipped_setting_flips_the_bytes(ros, board, setting):
    value = not leaves(f"{board}_actuator")[setting]
    got = first_command(ros, board, [ARM, DIRECTIONS], {setting: value})
    assert got == FLIPPED[board, setting]


def positions(ros, params):
    """Motor turns sent to [shoulder, elbow] for 1 rad at both joints: one node for each."""
    probe = Arm()
    probe.ready = {"shoulder", "elbow"}
    with ros.running(probe), odrive_node("shoulder", **params), odrive_node("elbow", **params):
        wait_for(lambda: probe.commands.get_subscription_count() == 2, 15.0, "the actuators")
        settle(1.0)  # ready

        def commanded():
            probe.command(pos_vel=True, pos1=1.0, pos2=1.0)  # a zero first unlocks each axis
            return probe.sent("shoulder", INPUT_POS) and probe.sent("elbow", INPUT_POS)

        wait_for(commanded, 15.0, "a position of both axes")
        return [
            struct.unpack("<f", bytes(probe.sent(n, INPUT_POS)[0].data[:4]))[0]
            for n in ("shoulder", "elbow")
        ]


@pytest.mark.limit(60)
@pytest.mark.parametrize("setting", [None, *AXES])
def test_an_odrive_axis_is_turned_by_its_invert(ros, setting):
    turns = [100.0 / (2 * 3.141592653589793), 50.0 / (2 * 3.141592653589793)]
    expected = [-t if axis == setting else t for axis, t in zip(AXES, turns, strict=True)]
    params = {setting: True} if setting else {}
    assert positions(ros, params) == pytest.approx(expected, rel=1e-6)


def test_every_setting_of_the_file_is_flipped_here():
    blocks = yaml.safe_load(DIRECTIONS.read_text())
    found = {(block, name) for block in blocks for name in leaves(block)}
    tested = {(f"{board}_actuator", setting) for board, setting in FLIPPED}
    tested |= {("odrive_actuator", axis) for axis in AXES}
    tested |= {(f"{wheel}_actuator", name) for wheel in WHEELS for name in WHEEL_SETTINGS}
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
        ("shoulder_actuator", {"directions": "[1.0, -1.0]"}, "is gone"),
    ],
)
def test_an_old_setting_stops_the_node(ros, node, params, word):
    if node == "shoulder_actuator":
        process = odrive_node("shoulder", **params)
    else:
        process = NodeProcess(argv(node, [ARM, DIRECTIONS], params))
    with process:
        assert process.wait_exit(15.0) not in (None, 0), process.output()
        assert word in process.output(), process.output()
