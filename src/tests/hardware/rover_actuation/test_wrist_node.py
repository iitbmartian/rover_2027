"""The wrist and base nodes as processes, with arm.yaml and a fake CAN driver."""

import math
import struct
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import (
    BaseCommand,
    BasePosition,
    CanFrame,
    WristCommand,
    WristEncoders,
)
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

CONFIG = Path(get_package_share_directory("rover_actuation")) / "config" / "arm.yaml"


def node(name):
    program = Path(get_package_prefix("rover_actuation")) / "lib" / "rover_actuation"
    return NodeProcess([str(program / f"{name}_node"), "--ros-args", "--params-file", str(CONFIG)])


class Declared:
    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


def check_parameters(probe, name):
    client = probe.create_client(ListParameters, f"{name}/list_parameters")
    assert client.wait_for_service(timeout_sec=10.0)
    future = client.call_async(ListParameters.Request())
    wait_for(future.done, 10.0, "the parameter list")
    params = yaml_parameters(CONFIG, name)
    assert params
    assert unknown_parameters(Declared(future.result().result.names), params) == []


def frame(node_id, kind, data):
    msg = CanFrame(node_id=node_id, type=kind, length=len(data))
    msg.data = list(data.ljust(8, b"\0"))
    msg.header.stamp.sec = 7
    return msg


def counts(probe, name, board):
    """The counters of the last diagnostics status of a board, or None."""
    rows = [
        s for m in probe.messages("diagnostics") for s in m.status if s.name == f"{name}: {board}"
    ]
    return {v.key: v.value for v in rows[-1].values} if rows else None


def connected(publisher, topic, probe, tx):
    wait_for(lambda: publisher.get_subscription_count() > 0, 10.0, f"a reader of {topic}")
    wait_for(lambda: probe.count_publishers(tx) > 0, 10.0, tx)


def test_wrist(ros):
    probe = Probe("wrist_probe")
    probe.listen("can/wrist/tx", CanFrame, 100)
    probe.listen("wrist_encoders", WristEncoders, 100)
    probe.listen("diagnostics", DiagnosticArray, 100)
    commands = probe.create_publisher(WristCommand, "wrist_commands", 10)
    boards = probe.create_publisher(CanFrame, "can/wrist/rx", 100)
    with ros.running(probe), node("wrist") as process:
        connected(commands, "wrist_commands", probe, "can/wrist/tx")
        connected(boards, "can/wrist/rx", probe, "can/wrist/tx")
        wait_for(lambda: probe.count_publishers("wrist_encoders") > 0)
        check_parameters(probe, "wrist")

        commands.publish(WristCommand(vel_l=math.nan, vel_r=0.0))
        commands.publish(WristCommand(vel_l=1.5, vel_r=-2.0))
        sent = probe.wait_for_messages("can/wrist/tx")
        assert len(sent) == 1  # the NaN command sent nothing
        assert (sent[0].node_id, sent[0].type, sent[0].length) == (5, 0, 8)
        assert bytes(sent[0].data) == struct.pack("<ff", 1.5, -2.0)

        boards.publish(frame(5, 1, bytes([1, 2, 3, 4])))  # short
        boards.publish(frame(5, 1, bytes([10, 20, 30, 40, 0b1001])))
        got = probe.wait_for_messages("wrist_encoders")
        assert len(got) == 1
        assert (got[0].quad_1, got[0].quad_2, got[0].acs_1, got[0].acs_2) == (10, 20, 30, 40)
        assert list(got[0].up_check) == [True, False, False, True]
        assert got[0].header.stamp.sec == 7
        boards.publish(frame(5, 3, bytes(8)))  # a type nobody reads, not counted
        want = {"board": "wrist", "decoded": "1", "ignored": "1", "refused": "1"}
        wait_for(lambda: counts(probe, "wrist", "wrist") == want, 10.0, "the wrist counters")
        assert_clean_exit(process.stop(), process.output())


def test_base(ros):
    probe = Probe("base_probe")
    probe.listen("can/base/tx", CanFrame, 100)
    probe.listen("base_position", BasePosition, 100)
    probe.listen("diagnostics", DiagnosticArray, 100)
    commands = probe.create_publisher(BaseCommand, "base_commands", 10)
    boards = probe.create_publisher(CanFrame, "can/base/rx", 100)
    with ros.running(probe), node("base") as process:
        connected(commands, "base_commands", probe, "can/base/tx")
        connected(boards, "can/base/rx", probe, "can/base/tx")
        wait_for(lambda: probe.count_publishers("base_position") > 0)
        check_parameters(probe, "base")

        commands.publish(BaseCommand(velocity=math.inf))
        commands.publish(BaseCommand(velocity=-3.0, position=9.0))
        sent = probe.wait_for_messages("can/base/tx")
        assert len(sent) == 1
        assert (sent[0].node_id, sent[0].type, sent[0].length) == (8, 0, 4)
        assert bytes(sent[0].data[:4]) == struct.pack("<f", -3.0)

        boards.publish(frame(8, 1, b"\0\0"))
        boards.publish(frame(8, 1, struct.pack("<f", 12.5)))
        got = probe.wait_for_messages("base_position")
        assert len(got) == 1
        assert got[0].position == 12.5
        boards.publish(frame(8, 3, bytes(8)))  # a type nobody reads, not counted
        want = {"board": "base", "decoded": "1", "ignored": "1", "refused": "1"}
        wait_for(lambda: counts(probe, "base", "base") == want, 10.0, "the base counters")
        assert_clean_exit(process.stop(), process.output())


def test_the_frames_are_ones_the_driver_accepts():
    """arm.yaml and can_bus.yaml name the same boards, message types and lengths."""
    bus_file = Path(get_package_share_directory("rover_can")) / "config" / "can_bus.yaml"
    bus = yaml_parameters(bus_file, "can_bus")
    arm = {name: yaml_parameters(CONFIG, name) for name in ("wrist", "base", "odrive")}

    def accepted(board, node_id, kind, length):
        assert bus[f"device.{board}.node_id"] == node_id
        board_class = bus[f"device.{board}.class"]
        rules = {
            bus[f"class.{board_class}.{m}.type"]: bus[f"class.{board_class}.{m}.length"]
            for m in bus[f"class.{board_class}.tx"]
        }
        assert rules.get(kind) == length, (board, kind)

    for name in ("wrist", "base"):
        p = arm[name]
        accepted(name, p["node_id"], p["command.type"], p["command.length"])
    p = arm["odrive"]
    for board, node_id in zip(p["devices"], p["node_ids"], strict=True):
        for message in ("axis_state", "controller_mode", "input_pos", "input_vel"):
            accepted(board, node_id, p[f"{message}.type"], p[f"{message}.length"])
