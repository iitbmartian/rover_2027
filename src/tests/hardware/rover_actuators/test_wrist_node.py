"""The wrist and base actuators and the gripper node as processes, with arm.yaml and a fake CAN
driver. The wrist and base readings are tested in rover_sensors."""

import math
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import (
    BaseCommand,
    CanFrame,
    GripperCommand,
    GripperReadings,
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

CONFIG = Path(get_package_share_directory("rover_actuators")) / "config" / "arm.yaml"
COMMAND, HEARTBEAT, REPLY, READINGS, LIMIT, START, CHECK = 18, 0, 1, 2, 10, 20, 31


def node(name, **params):
    program = Path(get_package_prefix("rover_actuators")) / "lib" / "rover_actuators"
    argv = [str(program / f"{name}_node"), "--ros-args", "--params-file", str(CONFIG)]
    for key, value in params.items():
        argv += ["-p", f"{key}:={value}"]
    return NodeProcess(argv)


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
    with ros.running(probe), node("wrist_actuator") as process:
        probe.connect()
        check_parameters(probe, "wrist_actuator")

        probe.commands.publish(WristCommand(vel_l=math.nan, vel_r=0.0))
        probe.commands.publish(WristCommand(vel_l=1.5, vel_r=0.0))
        probe.commands.publish(WristCommand(vel_l=1.0, vel_r=-0.5))
        wait_for(lambda: probe.sent(COMMAND), 10.0, "a command")
        settle(0.3)
        (sent,) = probe.sent(COMMAND)  # the refused commands sent nothing
        assert (sent.node_id, sent.length) == (9, 4)
        assert bytes(sent.data[:4]) == bytes([1, 255, 0, 128])
        wait_for(lambda: probe.status()[1].get("refused") == "2", 10.0, "the refused commands")
        check_sent_heartbeat(probe, 9)
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(60)
def test_base(ros):
    probe = Orders("base", BaseCommand, "base_commands")
    with ros.running(probe), node("base_actuator") as process:
        probe.connect()
        check_parameters(probe, "base_actuator")

        probe.commands.publish(BaseCommand(velocity=math.inf))
        probe.commands.publish(BaseCommand(velocity=-1.0, position=9.0, velocity_2=0.4))
        wait_for(lambda: probe.sent(COMMAND), 10.0, "a command")
        settle(0.3)
        (sent,) = probe.sent(COMMAND)
        assert (sent.node_id, sent.length) == (8, 4)
        assert bytes(sent.data[:4]) == bytes([0, 255, 1, 102])
        check_sent_heartbeat(probe, 8)
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(60)
def test_gripper(ros):
    probe = Board(
        "gripper", GripperCommand, GripperReadings, ("gripper_commands", "gripper_readings")
    )
    with ros.running(probe), node("gripper") as process:
        probe.connect()
        check_parameters(probe, "gripper")

        # not streaming: the start message is repeated and no heartbeat takes its place
        wait_for(lambda: len(probe.sent(START)) >= 5, 10.0, "start messages")
        assert {(m.node_id, m.length) for m in probe.sent(START)} == {(10, 0)}
        assert probe.sent(HEARTBEAT) == [] and probe.sent(CHECK) == []
        wait_for(lambda: probe.status()[2].get("streaming") == "false", 10.0, "not streaming")
        assert probe.status()[:2] == (DiagnosticStatus.ERROR, "not streaming: no readings")
        assert probe.sent(COMMAND) == []  # nothing to hold before the first command

        def stream():
            probe.board.publish(frame(10, READINGS, bytes([1, 255, 3, 4, 0])))
            return probe.status()[2].get("streaming") == "true"

        wait_for(stream, 10.0, "streaming")
        timer = probe.create_timer(
            0.05, lambda: probe.board.publish(frame(10, READINGS, bytes([1, 255, 3, 4, 0])))
        )
        got = probe.wait_for_messages("gripper_readings")[-1]
        assert (got.quad_1, got.quad_2, got.current_1, got.current_2, got.status) == (
            1,
            255,
            3,
            4,
            0,
        )
        wait_for(lambda: probe.sent(HEARTBEAT), 10.0, "heartbeats once it streams")
        starts = len(probe.sent(START))
        settle(0.5)
        assert len(probe.sent(START)) == starts  # no more start messages

        probe.commands.publish(GripperCommand(motor=0.0, servo=1.5))  # refused
        probe.commands.publish(GripperCommand(motor=-1.0, servo=1.0))
        wait_for(lambda: len(probe.sent(COMMAND)) >= 4, 10.0, "the command and the holds")
        data = [bytes(m.data[:3]) for m in probe.sent(COMMAND)]
        assert data[0] == bytes([255, 255, 1])
        assert set(data[1:]) == {bytes([0, 255, 0])}  # motor stopped, servo kept
        assert {(m.node_id, m.length) for m in probe.sent(COMMAND)} == {(10, 3)}
        check_heartbeat(probe, 10, 1)

        probe.destroy_timer(timer)  # the stream stops: started again
        starts = len(probe.sent(START))
        wait_for(lambda: len(probe.sent(START)) > starts + 2, 10.0, "start messages again")
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(40)
def test_the_gripper_sensor_check_asks_only_while_it_does_not_stream(ros):
    probe = Board(
        "gripper", GripperCommand, GripperReadings, ("gripper_commands", "gripper_readings")
    )
    with ros.running(probe), node("gripper", **{"sensor_check.period": 0.6}):
        probe.connect()
        wait_for(lambda: len(probe.sent(CHECK)) >= 2, 10.0, "sensor checks")
        assert {(m.node_id, m.length) for m in probe.sent(CHECK)} == {(10, 0)}


@pytest.mark.limit(40)
def test_topic_names_are_settings(ros):
    probe = Orders("wrist", WristCommand, "a_command")
    with ros.running(probe), node("wrist_actuator", command_topic="a_command"):
        probe.connect()
        probe.commands.publish(WristCommand(vel_l=0.0, vel_r=1.0))
        wait_for(lambda: probe.sent(COMMAND), 10.0, "a command")


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    "name,params,word",
    [
        ("wrist_actuator", {"command.pwm_max": 256}, "pwm_max"),
        ("wrist_actuator", {"command.vel_l.positive_direction": 2}, "positive_direction"),
        ("base_actuator", {"heartbeat.value_max": 300}, "value_max"),
        ("gripper", {"command.servo.max_value": 256}, "servo"),
        ("gripper", {"sensor_check.period": 0.2}, "sensor_check.period"),
    ],
)
def test_a_bad_parameter_stops_the_node(ros, name, params, word):
    with node(name, **params) as process:
        code = process.wait_exit(15.0)
        assert code not in (None, 0), process.output()
        assert word in process.output(), process.output()


def test_the_frames_are_ones_the_driver_accepts():
    """arm.yaml and can_bus.yaml name the same boards, message types and lengths."""
    bus_file = Path(get_package_share_directory("rover_can")) / "config" / "can_bus.yaml"
    bus = yaml_parameters(bus_file, "can_bus")
    blocks = {"wrist": "wrist_actuator", "base": "base_actuator"}
    names = ("wrist", "base", "gripper", "odrive")
    arm = {name: yaml_parameters(CONFIG, blocks.get(name, name)) for name in names}

    def accepted(board, node_id, kind, length):
        assert bus[f"device.{board}.node_id"] == node_id
        board_class = bus[f"device.{board}.class"]
        rules = {
            bus[f"class.{board_class}.{m}.type"]: bus[f"class.{board_class}.{m}.length"]
            for m in bus[f"class.{board_class}.tx"]
        }
        assert rules.get(kind) == length, (board, kind)

    for name in ("wrist", "base", "gripper"):
        p = arm[name]
        sent = ["command", "heartbeat"]
        if name == "gripper":
            sent += ["start", "sensor_check"]
        for message in sent:
            accepted(name, p["node_id"], p[f"{message}.type"], p[f"{message}.length"])
    p = arm["odrive"]
    for board, node_id in zip(p["devices"], p["node_ids"], strict=True):
        for message in ("axis_state", "controller_mode", "input_pos", "input_vel"):
            accepted(board, node_id, p[f"{message}.type"], p[f"{message}.length"])
