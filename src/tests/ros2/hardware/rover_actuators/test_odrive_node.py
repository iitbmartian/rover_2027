"""The actuator nodes of the two ODrives, shoulder_actuator and elbow_actuator (board_actuator_node,
class odrive), as processes. Each reads arm_position_commands and uses only its own axis, and its
readiness from hw/arm/<board>/odrive_status, played here by the probe. The parameters are the
odrive_actuator block of arm.yaml and directions.yaml and what rover_configs writes for the
board."""

import math
import struct
from contextlib import contextmanager
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix
from board_node import BoardNode
from configs_values import DRIVER_FILE, full, node_values
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.duration import Duration
from rover_msgs.msg import ArmCommand, CanFrame, OdriveStatus
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    settle,
    wait_for,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

AXIS_STATE, CONTROLLER_MODE, INPUT_POS, INPUT_VEL = 7, 11, 12, 13
BOARDS = {"shoulder": (1, 6, 100.0), "elbow": (2, 7, 50.0)}  # axis, node id, gear ratio


def field(offset, kind, scale=1.0):
    return {"offset": offset, "type": kind, "scale": scale}


def values(board):
    """What rover_configs writes for the node of board: configs/can/boards.yaml (class odrive)
    and configs/arm/boards.yaml."""
    axis, node_id, gear_ratio = BOARDS[board]
    return {
        "class": "odrive",
        "device": board,
        "node_id": node_id,
        "axis": axis,
        "id_shift": 5,
        "gear_ratio": gear_ratio,
        "zero_offset_turns": 0.0,
        "heartbeat_timeout": 0.5,
        "axis_state": {"type": AXIS_STATE, "length": 4, "state": field(0, "uint32")},
        "controller_mode": {
            "type": CONTROLLER_MODE,
            "length": 8,
            "control_mode": field(0, "uint32"),
            "input_mode": field(4, "uint32"),
        },
        "input_pos": {
            "type": INPUT_POS,
            "length": 8,
            "position": field(0, "float32"),
            "velocity_ff": field(4, "int16", 0.001),
        },
        "input_vel": {"type": INPUT_VEL, "length": 8, "velocity": field(0, "float32")},
        "closed_loop_state": 8,
        "position_mode": 3,
        "velocity_mode": 2,
        "passthrough_input": 1,
    }


def node(board, **params):
    actuator = BoardNode(f"{board}_actuator", "arm.yaml", "odrive_actuator", values(board), True)
    return NodeProcess(actuator.argv(**params))


class Arm(Probe):
    """The CAN driver's side of both nodes, and the reading side: a status for each board that
    `ready` names, ten times a second."""

    def __init__(self):
        super().__init__("odrive_probe")
        self.ready = set()
        self.commands = self.create_publisher(ArmCommand, "arm_position_commands", 10)
        self.status = {
            b: self.create_publisher(OdriveStatus, f"hw/arm/{b}/odrive_status", 100) for b in BOARDS
        }
        for board in BOARDS:
            self.listen(f"can/{board}/tx", CanFrame, 1000)
        self.listen("diagnostics", DiagnosticArray, 100)
        self.create_timer(0.1, self.beat)

    def say(self, board, ready=True, age=0.0, axis=None):
        msg = OdriveStatus(axis=axis or board, axis_state=8 if ready else 1, ready=ready)
        msg.header.stamp = (self.get_clock().now() - Duration(seconds=age)).to_msg()
        self.status[board].publish(msg)

    def beat(self):
        for board in BOARDS:
            if board in self.ready:
                self.say(board)

    def sent(self, board, kind):
        return [m for m in self.messages(f"can/{board}/tx") if m.type == kind]

    def refused(self, board):
        name = f"{board}_actuator: {board}"
        rows = [s for m in self.messages("diagnostics") for s in m.status if s.name == name]
        return int({v.key: v.value for v in rows[-1].values}["refused"]) if rows else None

    def command(self, **fields):
        """Sent until it is heard: zero first, as the guard asks after the start."""
        self.commands.publish(ArmCommand())
        settle(0.1)
        self.commands.publish(ArmCommand(**fields))
        settle(0.3)


@contextmanager
def both(ros, shoulder=(), elbow=()):
    probe = Arm()
    with (
        ros.running(probe),
        node("shoulder", **dict(shoulder)) as s,
        node("elbow", **dict(elbow)) as e,
    ):
        wait_for(lambda: probe.commands.get_subscription_count() == 2, 15.0, "both nodes")
        wait_for(lambda: all(probe.status[b].get_subscription_count() for b in BOARDS), 10.0, "")
        yield probe, s, e


@pytest.mark.limit(60)
def test_each_node_starts_its_own_odrive_and_uses_only_its_axis(ros):
    with both(ros) as (probe, shoulder, elbow):
        # no status: the start sequence repeats on each board's own topic, with its own node id
        wait_for(lambda: all(len(probe.sent(b, AXIS_STATE)) >= 2 for b in BOARDS), 10.0, "starts")
        for board, (_, node_id, _) in BOARDS.items():
            assert {m.node_id for m in probe.messages(f"can/{board}/tx")} == {node_id}
        probe.ready = {"shoulder", "elbow"}
        settle(1.5)  # confirmed: the start sequence stops
        probe.command(pos_vel=True, pos1=math.pi, pos2=-math.pi / 2)
        wait_for(lambda: all(probe.sent(b, INPUT_POS) for b in BOARDS), 10.0, "the setpoints")
        turns = {b: struct.unpack("<f", bytes(probe.sent(b, INPUT_POS)[-1].data[:4]))[0]
                 for b in BOARDS}  # fmt: skip
        assert turns == {"shoulder": pytest.approx(50.0), "elbow": pytest.approx(-12.5)}
        probe.command(pos_vel=False, vel1=0.0, vel2=2 * math.pi)
        wait_for(lambda: all(probe.sent(b, INPUT_VEL) for b in BOARDS), 10.0, "the velocities")
        speed = {b: struct.unpack("<f", bytes(probe.sent(b, INPUT_VEL)[-1].data[:4]))[0]
                 for b in BOARDS}  # fmt: skip
        assert speed == {"shoulder": 0.0, "elbow": pytest.approx(50.0)}
        for process in (shoulder, elbow):
            assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(60)
def test_the_other_axis_not_ready_does_not_stop_this_one(ros):
    with both(ros) as (probe, _, elbow):
        probe.ready = {"shoulder"}  # the elbow is silent
        settle(1.0)
        probe.command(pos_vel=True, pos1=1.0, pos2=1.0)
        wait_for(lambda: probe.sent("shoulder", INPUT_POS), 10.0, "the shoulder's setpoint")
        wait_for(lambda: probe.refused("elbow") == 2, 10.0, "the elbow's refusals")
        assert probe.sent("elbow", INPUT_POS) == []
        assert probe.refused("shoulder") == 0
        wait_for(lambda: "odrive_status for 'elbow' yet" in elbow.output(), 10.0, "the warning")


@pytest.mark.limit(60)
def test_its_own_axis_out_of_limit_refuses_only_this_one(ros):
    limits = {"shoulder.min_position": -1.0, "shoulder.max_position": 1.0}
    with both(ros, shoulder=limits, elbow=limits) as (probe, shoulder, _):
        probe.ready = {"shoulder", "elbow"}
        settle(1.0)
        probe.command(pos_vel=True, pos1=1.5, pos2=1.5)  # outside the shoulder's limit only
        wait_for(lambda: probe.sent("elbow", INPUT_POS), 10.0, "the elbow's setpoint")
        wait_for(lambda: probe.refused("shoulder") == 1, 10.0, "the shoulder's refusal")
        assert probe.sent("shoulder", INPUT_POS) == []
        assert "outside shoulder.max_velocity or min_position..max_position" in shoulder.output()
        probe.commands.publish(ArmCommand(pos_vel=True, pos1=0.5, pos2=1.5))
        wait_for(lambda: probe.sent("shoulder", INPUT_POS), 10.0, "inside the limit")


@pytest.mark.limit(60)
def test_an_old_status_does_not_count_and_another_boards_status_is_said(ros):
    probe = Arm()
    with ros.running(probe), node("shoulder") as process:
        wait_for(probe.status["shoulder"].get_subscription_count, 15.0, "the actuator")
        probe.say("shoulder", axis="elbow")  # a status of another board on this topic
        wait_for(lambda: "names axis 'elbow'" in process.output(), 10.0, "the warning")
        probe.command(pos_vel=True, pos1=1.0)
        for _ in range(5):  # what queued up while the process stood still
            probe.say("shoulder", age=2.0)
            settle(0.05)
            probe.commands.publish(ArmCommand(pos_vel=True, pos1=1.0))
        settle(0.3)
        assert probe.sent("shoulder", INPUT_POS) == []
        assert "does not count as fresh" in process.output()
        probe.ready = {"shoulder"}

        def commanded():
            probe.commands.publish(ArmCommand(pos_vel=True, pos1=1.0))
            settle(0.1)
            return probe.sent("shoulder", INPUT_POS)

        wait_for(commanded, 10.0, "a setpoint after a fresh status")
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(30)
@pytest.mark.parametrize(
    "parameter,word",
    [
        ("axis:=3", "axis"),
        ("shoulder.invert:=1.0", "invert"),
        ("gear_ratio:=0.0", "gear_ratio"),
        ("input_pos.length:=4", "offset"),
        ("gear_ratios:=[0.0,50.0]", "gear_ratios is gone"),
        ("active_axes:=[1]", "active_axes is gone"),
        ("max_velocity:=1.0", "<board>.max_velocity"),
        ("shoulder.max_velocity:=-1.0", "max_velocity"),
    ],
)
def test_bad_parameters_stop_the_node(ros, parameter, word):
    name, value = parameter.split(":=")
    with node("shoulder", **{name: value}) as process:
        assert process.wait_exit(15.0) not in (None, 0), process.output()
        assert word in process.output(), process.output()


def flat(tree, prefix=""):
    out = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            out.update(flat(value, f"{prefix}{key}."))
        else:
            out[f"{prefix}{key}"] = value
    return out


def test_the_frames_are_ones_the_driver_accepts():
    """The driver file and what configs/ gives each node name the same boards, message types and
    lengths."""
    bus = yaml_parameters(full(DRIVER_FILE), "can_bus_can0")

    def accepted(board, node_id, kind, length):
        assert bus[f"device.{board}.node_id"] == node_id
        board_class = bus[f"device.{board}.class"]
        rules = {
            bus[f"class.{board_class}.{m}.type"]: bus[f"class.{board_class}.{m}.length"]
            for m in bus[f"class.{board_class}.tx"]
        }
        assert rules.get(kind) == length, (board, kind)

    for board in BOARDS:  # one node per ODrive, with the values of its board
        p = flat(node_values(f"{board}_actuator"))
        for message in ("axis_state", "controller_mode", "input_pos", "input_vel"):
            accepted(p["device"], p["node_id"], p[f"{message}.type"], p[f"{message}.length"])


@pytest.mark.limit(40)
def test_a_node_started_without_configs_names_the_file(ros):
    """The CAN values have no default in the code: a node without its generated file stops."""
    program = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    argv = [str(program / "board_actuator_node"), "--ros-args", "-r", "__node:=shoulder_actuator"]
    argv += ["-p", "device:=shoulder", "-p", "class:=odrive"]
    with NodeProcess(argv) as process:
        code = process.wait_exit(15.0)
        assert code not in (None, 0), process.output()
        assert "is unset" in process.output(), process.output()
        assert "configs/can/boards.yaml (class odrive)" in process.output(), process.output()
