"""Every setting of rover_actuators config/directions.yaml is flipped here and what is sent has to
turn with it. The file as it is sends the bytes the nodes sent before it existed."""

import struct
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from board_node import BoardNode
from rover_test_utils import NodeProcess, settle, wait_for, yaml_parameters
from test_odrive_node import Arm, values
from test_odrive_node import node as odrive_node

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_actuators"))
DIRECTIONS = SHARE / "config" / "directions.yaml"
INPUT_POS = 12
AXES = ("shoulder.invert", "elbow.invert")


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


@pytest.mark.limit(40)
def test_a_node_without_its_directions_stops_and_names_the_first(ros):
    """No direction has a default in the code: the file that sets them is part of the start."""
    node = BoardNode("shoulder_actuator", "arm.yaml", "odrive_actuator", values("shoulder"))
    files = [node.file()]
    with NodeProcess(argv("shoulder_actuator", files, {})) as process:
        assert process.wait_exit(15.0) not in (None, 0), process.output()
        assert "parameter shoulder.invert is unset" in process.output(), process.output()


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
    assert found == {("odrive_actuator", axis) for axis in AXES}


@pytest.mark.limit(40)
def test_an_old_setting_stops_the_node(ros):
    with odrive_node("shoulder", directions="[1.0, -1.0]") as process:
        assert process.wait_exit(15.0) not in (None, 0), process.output()
        assert "is gone" in process.output(), process.output()
