"""The wrist and link base actuator nodes as processes, with arm.yaml and a fake CAN driver. The
readings are tested in rover_sensors, the gripper in test_gripper_node.py."""

import math
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import DRIVER_FILE, full, node_values
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import (
    BaseCommand,
    CanFrame,
    WristCommand,
)
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)

pytestmark = pytest.mark.ros

CONFIG = full(
    Path(get_package_share_directory("rover_actuators")) / "config" / "arm.yaml", directions=True
)
COMMAND, HEARTBEAT, REPLY, READINGS, LIMIT = 18, 0, 1, 2, 10


def node(name, **params):
    program = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    argv = [str(program / "board_actuator_node"), "--ros-args", "-r", f"__node:={name}"]
    argv += ["--params-file", str(CONFIG)]
    for key, value in params.items():
        argv += ["-p", f"{key}:={value}"]
    return NodeProcess(argv)


def flatten(tree, prefix=""):
    out = {}
    for key, value in tree.items():
        if isinstance(value, dict):
            out.update(flatten(value, f"{prefix}{key}."))
        else:
            out[f"{prefix}{key}"] = value
    return out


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
    msg.data = list(bytes(data).ljust(8, b"\0"))
    msg.header.stamp.sec = 7
    return msg


class Board(Probe):
    """The CAN driver's side of one node."""

    def __init__(self, name, command_type, readings_type, topics):
        super().__init__(f"{name}_probe")
        self.name = name
        self.listen(f"can/{name}/tx", CanFrame, 1000)
        self.listen("diagnostics", DiagnosticArray, 100)
        self.listen(topics[1], readings_type, 100)
        self.readings_topic = topics[1]
        self.command_topic = topics[0]
        self.commands = self.create_publisher(command_type, topics[0], 10)
        self.board = self.create_publisher(CanFrame, f"can/{name}/rx", 100)

    def connect(self):
        wait_for(self.commands.get_subscription_count, 10.0, f"a reader of {self.command_topic}")
        wait_for(self.board.get_subscription_count, 10.0, "a reader of the board's frames")
        wait_for(lambda: self.count_publishers(f"can/{self.name}/tx"), 10.0, "tx")
        wait_for(lambda: self.count_publishers(self.readings_topic), 10.0, self.readings_topic)
        settle(0.3)

    def sent(self, kind):
        return [m for m in self.messages(f"can/{self.name}/tx") if m.type == kind]

    def status(self):
        """(level, message, values) of the last diagnostics status of the board."""
        rows = [
            s
            for m in self.messages("diagnostics")
            for s in m.status
            if s.name == f"{self.name}: {self.name}"
        ]
        if not rows:
            return None, "", {}
        return rows[-1].level, rows[-1].message, {v.key: v.value for v in rows[-1].values}

    def answer_heartbeats(self, node_id, size):
        """Reply to the newest heartbeat as the board does: the sum, cut to `size` bytes."""
        beats = self.sent(HEARTBEAT)
        if beats:
            total = int(beats[-1].data[0]) + int(beats[-1].data[1])
            reply = (total % 256**size).to_bytes(size, "little")
            self.board.publish(frame(node_id, REPLY, reply))


def check_heartbeat(probe, node_id, size):
    def silent():
        return probe.status()[2].get("heartbeat") == "silent"

    wait_for(silent, 10.0, "a silent board in diagnostics")
    assert probe.status()[0] == DiagnosticStatus.ERROR
    beats = probe.sent(HEARTBEAT)
    assert {(m.node_id, m.length) for m in beats} == {(node_id, 2)}
    assert len({tuple(m.data[:2]) for m in beats}) > 1  # random

    def answered():
        probe.answer_heartbeats(node_id, size)
        return probe.status()[2].get("heartbeat") == "ok"

    wait_for(answered, 10.0, "a board that answers")

    def wrong():
        probe.board.publish(frame(node_id, REPLY, bytes([0xFF] * size)))
        probe.board.publish(frame(node_id, REPLY, bytes([0xFF] * size)))
        return probe.status()[2].get("heartbeat") == "wrong"

    wait_for(wrong, 10.0, "a wrong reply in diagnostics")


class Orders(Probe):
    """The CAN driver's side of one actuator node."""

    def __init__(self, board, command_type, command_topic):
        super().__init__(f"{board}_probe")
        self.board_name, self.command_topic = board, command_topic
        self.listen(f"can/{board}/tx", CanFrame, 1000)
        self.listen("diagnostics", DiagnosticArray, 100)
        self.commands = self.create_publisher(command_type, command_topic, 10)

    def connect(self):
        wait_for(self.commands.get_subscription_count, 10.0, f"a reader of {self.command_topic}")
        wait_for(lambda: self.count_publishers(f"can/{self.board_name}/tx"), 10.0, "tx")
        settle(0.3)
        assert self.count_subscribers(f"can/{self.board_name}/rx") == 0  # it reads no board

    def sent(self, kind):
        return [m for m in self.messages(f"can/{self.board_name}/tx") if m.type == kind]

    def status(self):
        name = f"{self.board_name}_actuator: {self.board_name}"
        rows = [s for m in self.messages("diagnostics") for s in m.status if s.name == name]
        if not rows:
            return None, {}
        return rows[-1].level, {v.key: v.value for v in rows[-1].values}


def check_sent_heartbeat(probe, node_id):
    wait_for(lambda: len(probe.sent(HEARTBEAT)) >= 3, 10.0, "heartbeats")
    beats = probe.sent(HEARTBEAT)
    assert {(m.node_id, m.length) for m in beats} == {(node_id, 2)}
    assert len({tuple(m.data[:2]) for m in beats}) > 1  # random
    wait_for(lambda: probe.status()[1].get("heartbeat") == "sending", 10.0, "sending")


@pytest.mark.limit(60)
def test_wrist(ros):
    probe = Orders("wrist", WristCommand, "wrist_commands")
    with ros.running(probe), node("wrist_actuator", pause_as_zero=0.5) as process:
        probe.connect()
        check_parameters(probe, "wrist_actuator")

        probe.commands.publish(WristCommand(vel_l=0.1, vel_r=0.0))  # refused, starts the pause
        settle(1.0)  # the next command comes after a pause, so it goes through
        # one command is kept, so each is given a moment
        probe.commands.publish(WristCommand(vel_l=math.nan, vel_r=0.0))
        settle(0.1)
        probe.commands.publish(WristCommand(vel_l=1.5, vel_r=0.0))
        settle(0.1)
        probe.commands.publish(WristCommand(vel_l=1.0, vel_r=-0.5))
        wait_for(lambda: probe.sent(COMMAND), 10.0, "a command")
        settle(0.3)
        (sent,) = probe.sent(COMMAND)  # the refused commands sent nothing
        assert (sent.node_id, sent.length) == (9, 4)
        assert bytes(sent.data[:4]) == bytes([1, 255, 0, 128])
        wait_for(lambda: probe.status()[1].get("refused") == "3", 10.0, "the refused commands")
        check_sent_heartbeat(probe, 9)
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(60)
def test_base(ros):
    probe = Orders("base", BaseCommand, "base_commands")
    with ros.running(probe), node("base_actuator", pause_as_zero=0.5) as process:
        probe.connect()
        check_parameters(probe, "base_actuator")

        probe.commands.publish(BaseCommand(velocity=0.1))  # refused, starts the pause
        settle(1.0)  # the next command comes after a pause, so it goes through
        probe.commands.publish(BaseCommand(velocity=math.inf))
        settle(0.1)  # one command is kept
        probe.commands.publish(BaseCommand(velocity=-1.0, position=9.0, velocity_2=0.4))
        wait_for(lambda: probe.sent(COMMAND), 10.0, "a command")
        settle(0.3)
        (sent,) = probe.sent(COMMAND)
        assert (sent.node_id, sent.length) == (8, 4)
        assert bytes(sent.data[:4]) == bytes([0, 255, 1, 102])
        check_sent_heartbeat(probe, 8)
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(40)
def test_topic_names_are_settings(ros):
    probe = Orders("wrist", WristCommand, "a_command")
    with ros.running(probe), node("wrist_actuator", command_topic="a_command", pause_as_zero=0.5):
        probe.connect()
        probe.commands.publish(WristCommand(vel_l=0.1, vel_r=0.0))  # refused, starts the pause
        settle(1.0)  # the next command comes after a pause, so it goes through
        probe.commands.publish(WristCommand(vel_l=0.0, vel_r=1.0))
        wait_for(lambda: probe.sent(COMMAND), 10.0, "a command")


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    "name,params,word",
    [
        ("wrist_actuator", {"command.pwm_max": 256}, "pwm_max"),
        ("wrist_actuator", {"command.vel_l.positive_direction": 2}, "positive_direction"),
        ("base_actuator", {"heartbeat.value_max": 300}, "value_max"),
        # a class the one board node does not serve
        ("wrist_actuator", {"class": "wing"}, "class is wing, which this node does not serve"),
    ],
)
def test_a_bad_parameter_stops_the_node(ros, name, params, word):
    with node(name, **params) as process:
        code = process.wait_exit(15.0)
        assert code not in (None, 0), process.output()
        assert word in process.output(), process.output()


def test_the_frames_are_ones_the_driver_accepts():
    """arm.yaml and the driver file name the same boards, message types and lengths."""
    bus_file = DRIVER_FILE
    bus = yaml_parameters(full(bus_file), "can_bus")
    names = ("wrist_actuator", "base_actuator", "gripper_actuator")
    arm = {name: yaml_parameters(CONFIG, name) for name in names}

    def accepted(board, node_id, kind, length):
        assert bus[f"device.{board}.node_id"] == node_id
        board_class = bus[f"device.{board}.class"]
        rules = {
            bus[f"class.{board_class}.{m}.type"]: bus[f"class.{board_class}.{m}.length"]
            for m in bus[f"class.{board_class}.tx"]
        }
        assert rules.get(kind) == length, (board, kind)

    for name in names[:3]:
        p = arm[name]
        sent = ["command", "heartbeat"]
        if name == "gripper_actuator":
            sent += ["start", "sensor_check"]
        for message in sent:
            accepted(p["device"], p["node_id"], p[f"{message}.type"], p[f"{message}.length"])
    for board in ("shoulder", "elbow"):  # one node per ODrive, with the values of its board
        p = flatten(node_values(f"{board}_actuator"))
        for message in ("axis_state", "controller_mode", "input_pos", "input_vel"):
            accepted(p["device"], p["node_id"], p[f"{message}.type"], p[f"{message}.length"])


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    "name,file",
    [
        ("fr_actuator", "wheel.yaml"),
        ("wrist_actuator", "wrist.yaml"),
        ("base_actuator", "base.yaml"),
        ("gripper_actuator", "gripper.yaml"),
        ("shoulder_actuator", "odrive.yaml"),
    ],
)
def test_a_node_started_without_configs_names_the_file(ros, name, file):
    """The CAN values have no default in the code: a node without its generated file stops."""
    program = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    board_class = file.removesuffix(".yaml")
    argv = [str(program / "board_actuator_node"), "--ros-args", "-r", f"__node:={name}"]
    argv += ["-p", "device:=wrist", "-p", f"class:={board_class}"]
    with NodeProcess(argv) as process:
        code = process.wait_exit(15.0)
        assert code not in (None, 0), process.output()
        assert "is unset" in process.output(), process.output()
        assert f"configs/can/classes/{file}" in process.output(), process.output()
