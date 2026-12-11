"""The gripper_actuator node as a process, with arm.yaml, a fake CAN driver and fake readings."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import CanFrame, GripperCommand, GripperReadings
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

SHARE = Path(get_package_share_directory("rover_actuators"))
CONFIG = full(SHARE / "config" / "arm.yaml", directions=True)
PROGRAM = Path(get_package_prefix("rover_actuators")) / "lib/rover_actuators/gripper_actuator_node"
NAME, STATUS = "gripper_actuator", "gripper_actuator: gripper"
COMMAND, HEARTBEAT, START, CHECK = 18, 0, 20, 31


class Declared:
    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


def node(**params):
    argv = [str(PROGRAM), "--ros-args", "--params-file", str(CONFIG)]
    # no estop node runs beside these tests: the watchdog of a silent e-stop has its own
    for key, value in {"estop_timeout": 0.0, **params}.items():
        argv += ["-p", f"{key}:={value}"]
    return NodeProcess(argv)


def check_parameters(probe, name):
    client = probe.create_client(ListParameters, f"{name}/list_parameters")
    assert client.wait_for_service(timeout_sec=10.0)
    future = client.call_async(ListParameters.Request())
    wait_for(future.done, 10.0, "the parameter list")
    params = yaml_parameters(CONFIG, name)
    assert params
    assert unknown_parameters(Declared(future.result().result.names), params) == []


def frame(kind, data):
    msg = CanFrame(node_id=10, type=kind, length=len(data))
    msg.data = list(bytes(data).ljust(8, b"\0"))
    msg.header.stamp.sec = 7
    return msg


def status(probe, name):
    """(level, message, values) of the last diagnostics status of the board."""
    rows = [s for m in probe.messages("diagnostics") for s in m.status if s.name == name]
    if not rows:
        return None, "", {}
    return rows[-1].level, rows[-1].message, {v.key: v.value for v in rows[-1].values}


class Board(Probe):
    """The CAN driver's side of the node, and the gripper_readings of the reading side."""

    def __init__(self):
        super().__init__("gripper_probe")
        self.listen("can/gripper/tx", CanFrame, 1000)
        self.listen("diagnostics", DiagnosticArray, 100)
        self.commands = self.create_publisher(GripperCommand, "gripper_commands", 10)
        self.readings = self.create_publisher(GripperReadings, "gripper_readings", 100)

    def connect(self):
        wait_for(self.commands.get_subscription_count, 10.0, "a reader of the commands")
        wait_for(self.readings.get_subscription_count, 10.0, "a reader of the readings")
        wait_for(lambda: self.count_publishers("can/gripper/tx"), 10.0, "tx")
        settle(0.3)

    def sent(self, kind):
        return [m for m in self.messages("can/gripper/tx") if m.type == kind]


@pytest.mark.limit(60)
def test_gripper(ros):
    probe = Board()
    with ros.running(probe), node(pause_as_zero=0.5) as process:
        probe.connect()
        check_parameters(probe, NAME)
        assert probe.count_subscribers("can/gripper/rx") == 0  # it reads nothing from the bus

        # not streaming: the start message is repeated and no heartbeat takes its place
        wait_for(lambda: len(probe.sent(START)) >= 5, 10.0, "start messages")
        assert {(m.node_id, m.length) for m in probe.sent(START)} == {(10, 0)}
        assert probe.sent(HEARTBEAT) == [] and probe.sent(CHECK) == []
        wait_for(lambda: status(probe, STATUS)[2].get("heartbeat") == "paused", 10.0, "paused")
        assert probe.sent(COMMAND) == []  # nothing to hold before the first command

        timer = probe.create_timer(0.05, lambda: probe.readings.publish(GripperReadings()))
        wait_for(lambda: len(probe.sent(HEARTBEAT)) >= 4, 10.0, "heartbeats once it streams")
        beats = probe.sent(HEARTBEAT)
        assert {(m.node_id, m.length) for m in beats} == {(10, 2)}
        assert len({tuple(m.data[:2]) for m in beats}) > 1  # random
        starts = len(probe.sent(START))
        settle(0.5)
        assert len(probe.sent(START)) == starts  # no more start messages

        probe.commands.publish(GripperCommand(motor=0.1, servo=0.5))  # refused, starts the pause
        settle(1.0)  # the next command comes after a pause, so it goes through
        probe.commands.publish(GripperCommand(motor=0.0, servo=1.5))  # refused
        settle(0.1)  # one command is kept
        probe.commands.publish(GripperCommand(motor=-1.0, servo=1.0))
        wait_for(lambda: len(probe.sent(COMMAND)) >= 4, 10.0, "the command and the holds")
        data = [bytes(m.data[:3]) for m in probe.sent(COMMAND)]
        assert data[0] == bytes([255, 255, 1])
        assert set(data[1:]) == {bytes([0, 255, 0])}  # motor stopped, servo kept
        assert {(m.node_id, m.length) for m in probe.sent(COMMAND)} == {(10, 3)}
        wait_for(
            lambda: status(probe, STATUS)[2].get("refused") == "2", 10.0, "the refused commands"
        )

        # the readings stop, the stream or the reading side being gone: started again, no heartbeat
        probe.destroy_timer(timer)
        starts = len(probe.sent(START))
        wait_for(lambda: len(probe.sent(START)) > starts + 2, 10.0, "start messages again")
        settle(0.3)
        count = len(probe.sent(HEARTBEAT))
        settle(0.5)
        assert len(probe.sent(HEARTBEAT)) == count
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(40)
def test_the_gripper_sensor_check_asks_only_while_it_does_not_stream(ros):
    probe = Board()
    with ros.running(probe), node(**{"sensor_check.period": 0.6}):
        probe.connect()
        wait_for(lambda: len(probe.sent(CHECK)) >= 2, 10.0, "sensor checks")
        assert {(m.node_id, m.length) for m in probe.sent(CHECK)} == {(10, 0)}


@pytest.mark.limit(40)
@pytest.mark.parametrize(
    "params,word",
    [
        ({"command.servo.max_value": 256}, "servo"),
        ({"sensor_check.period": 0.2}, "sensor_check.period"),
    ],
)
def test_a_bad_parameter_stops_the_node(params, word):
    with node(**params) as process:
        code = process.wait_exit(15.0)
        assert code not in (None, 0), process.output()
        assert word in process.output(), process.output()
