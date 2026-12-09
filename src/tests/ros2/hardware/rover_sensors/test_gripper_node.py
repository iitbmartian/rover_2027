"""The gripper_sensor node as a process, with arm.yaml and a fake CAN driver."""

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import CanFrame, GripperReadings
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

SHARE = Path(get_package_share_directory("rover_sensors"))
CONFIG = full(SHARE / "config" / "arm.yaml")
PROGRAM = Path(get_package_prefix("rover_sensors")) / "lib/rover_sensors/gripper_sensor_node"
NAME, STATUS = "gripper_sensor", "gripper_sensor: gripper"
HEARTBEAT_REPLY, READINGS = 1, 2


class Declared:
    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


def node(**params):
    argv = [str(PROGRAM), "--ros-args", "--params-file", str(CONFIG)]
    for key, value in params.items():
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


@pytest.mark.limit(60)
def test_readings_and_streaming(ros):
    probe = Probe("gripper_sensor_probe")
    probe.listen("diagnostics", DiagnosticArray, 100)
    probe.listen("gripper_readings", GripperReadings, 100)
    board = probe.create_publisher(CanFrame, "can/gripper/rx", 100)
    with ros.running(probe), node() as process:
        wait_for(board.get_subscription_count, 10.0, "a reader of the board's frames")
        check_parameters(probe, NAME)
        assert probe.count_publishers("can/gripper/tx") == 0  # it sends nothing to the bus
        wait_for(lambda: status(probe, STATUS)[2].get("streaming") == "false", 10.0, "status")
        assert status(probe, STATUS)[:2] == (DiagnosticStatus.ERROR, "not streaming: no readings")

        board.publish(frame(READINGS, bytes(4)))  # short
        board.publish(frame(HEARTBEAT_REPLY, bytes([3])))  # not read here, not counted
        data = bytes([1, 255, 3, 4, 0])
        timer = probe.create_timer(0.05, lambda: board.publish(frame(READINGS, data)))
        got = probe.wait_for_messages("gripper_readings")[-1]
        assert (got.quad_1, got.quad_2, got.current_1, got.current_2, got.status) == (
            1,
            255,
            3,
            4,
            0,
        )
        assert got.header.stamp.sec == 7

        def streaming():
            level, _, values = status(probe, STATUS)
            return values.get("streaming") == "true" and level == DiagnosticStatus.OK

        wait_for(streaming, 10.0, "streaming")
        assert status(probe, STATUS)[2]["ignored"] == "1"
        probe.destroy_timer(timer)
        wait_for(lambda: status(probe, STATUS)[2].get("streaming") == "false", 10.0, "stopped")
        settle(0.2)
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(40)
def test_a_bad_parameter_stops_the_node():
    with node(**{"start.readings_timeout": 0.0}) as process:
        assert process.wait_exit(15.0) not in (None, 0), process.output()
        assert "readings_timeout" in process.output(), process.output()
