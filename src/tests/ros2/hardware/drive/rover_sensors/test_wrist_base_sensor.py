"""The wrist and base sensors as processes, with arm.yaml and the frames a fake CAN driver gives."""

import struct
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import BaseReadings, CanFrame, WristReadings
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    settle,
    unknown_parameters,
    wait_for,
    yaml_parameters,
)
from std_msgs.msg import Int8MultiArray

pytestmark = pytest.mark.ros

CONFIG = full(Path(get_package_share_directory("rover_sensors")) / "config" / "arm.yaml")
HEARTBEAT_REPLY, READINGS, LIMIT = 1, 2, 10


def node(name, **params):
    program = Path(get_package_prefix("rover_sensors")) / "lib" / "rover_sensors"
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
    """The CAN driver's side of one sensor node."""

    def __init__(self, board, readings_type, readings_topic):
        super().__init__(f"{board}_probe")
        self.board_name, self.readings_topic = board, readings_topic
        self.listen("diagnostics", DiagnosticArray, 100)
        self.listen(readings_topic, readings_type, 100)
        self.board = self.create_publisher(CanFrame, f"can/{board}/rx", 100)

    def connect(self):
        wait_for(self.board.get_subscription_count, 10.0, "a reader of the board's frames")
        wait_for(lambda: self.count_publishers(self.readings_topic), 10.0, self.readings_topic)
        settle(0.3)
        assert self.count_publishers(f"can/{self.board_name}/tx") == 0  # it sends nothing

    def counted(self, decoded, ignored):
        name = f"{self.board_name}_sensor: {self.board_name}"

        def reached():
            rows = [s for m in self.messages("diagnostics") for s in m.status if s.name == name]
            values = {v.key: v.value for v in rows[-1].values} if rows else {}
            return (values.get("decoded"), values.get("ignored")) == (decoded, ignored)

        wait_for(reached, 10.0, f"the counters of {name}")


@pytest.mark.limit(60)
def test_wrist(ros):
    probe = Board("wrist", WristReadings, "wrist_readings")
    with ros.running(probe), node("wrist_sensor") as process:
        probe.connect()
        check_parameters(probe, "wrist_sensor")
        probe.board.publish(frame(9, READINGS, bytes(7)))  # short
        probe.board.publish(frame(9, READINGS, struct.pack("<HHHH", 65535, 0x1234, 4095, 7)))
        (got,) = probe.wait_for_messages("wrist_readings")
        assert (got.quad_1, got.quad_2, got.current_1, got.current_2) == (65535, 0x1234, 4095, 7)
        assert got.header.stamp.sec == 7
        # types nobody reads here, the heartbeat reply among them: not counted
        probe.board.publish(frame(9, 5, bytes(8)))
        probe.board.publish(frame(9, HEARTBEAT_REPLY, bytes(2)))
        settle(0.7)
        probe.counted("1", "1")
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(60)
def test_base(ros):
    probe = Board("base", BaseReadings, "base_readings")
    probe.listen("ls_base", Int8MultiArray, 100)
    with ros.running(probe), node("base_sensor") as process:
        probe.connect()
        wait_for(lambda: probe.count_publishers("ls_base"), 10.0, "ls_base")
        check_parameters(probe, "base_sensor")
        probe.board.publish(frame(8, READINGS, bytes(5)))  # short
        probe.board.publish(frame(8, READINGS, struct.pack("<HHH", 1, 4999, 2748)))
        (got,) = probe.wait_for_messages("base_readings")
        assert (got.quad_1, got.quad_2, got.current) == (1, 4999, 2748)
        probe.board.publish(frame(8, LIMIT, bytes([0, 1])))
        probe.wait_for_messages("ls_base")
        assert probe.data("ls_base") == [[0, 1]]
        probe.counted("2", "1")
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(40)
def test_topic_names_are_settings(ros):
    probe = Board("wrist", WristReadings, "a_reading")
    with ros.running(probe), node("wrist_sensor", readings_topic="a_reading"):
        probe.connect()
        probe.board.publish(frame(9, READINGS, bytes(8)))
        probe.wait_for_messages("a_reading")


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    "name,params,word",
    [
        ("base_sensor", {"limit.type": 2}, "differ"),
        ("wrist_sensor", {"feedback.length": 6}, "outside"),
    ],
)
def test_a_bad_parameter_stops_the_node(ros, name, params, word):
    with node(name, **params) as process:
        code = process.wait_exit(15.0)
        assert code not in (None, 0), process.output()
        assert word in process.output(), process.output()
