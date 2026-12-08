"""The odrive_sensor node as a process, with arm.yaml and fake ODrive heartbeats."""

import struct
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import CanFrame, OdriveStatus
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
PROGRAM = Path(get_package_prefix("rover_sensors")) / "lib/rover_sensors/odrive_sensor_node"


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


def heartbeat(state, length=8):
    msg = CanFrame(node_id=6, type=1, length=length)
    msg.data = list(struct.pack("<IBBBB", 0, state, 0, 0, 0))
    msg.header.stamp.sec = 7
    return msg


def counts(probe, name):
    rows = [s for m in probe.messages("diagnostics") for s in m.status if s.name == name]
    return {v.key: v.value for v in rows[-1].values} if rows else {}


@pytest.mark.limit(60)
def test_status_per_heartbeat_and_one_when_it_stops(ros):
    probe = Probe("odrive_sensor_probe")
    probe.listen("diagnostics", DiagnosticArray, 100)
    probe.listen("odrive_status", OdriveStatus, 100)
    board = probe.create_publisher(CanFrame, "can/shoulder/rx", 100)
    with ros.running(probe), node() as process:
        wait_for(board.get_subscription_count, 10.0, "a reader of the board's frames")
        wait_for(lambda: probe.count_publishers("odrive_status"), 10.0, "odrive_status")
        check_parameters(probe, "odrive_sensor")
        assert probe.count_publishers("can/shoulder/tx") == 0
        settle(0.3)
        board.publish(heartbeat(8, length=3))  # short
        board.publish(heartbeat(8))
        (got,) = probe.wait_for_messages("odrive_status")
        assert (got.axis, got.axis_state, got.axis_error, got.procedure_result) == (
            "shoulder",
            8,
            0,
            0,
        )
        assert got.ready and not got.heartbeat_lost and got.header.stamp.sec == 7
        lost = probe.wait_for_messages("odrive_status", 2, 5.0)[1]
        assert (lost.axis, lost.ready, lost.heartbeat_lost, lost.axis_state) == (
            "shoulder",
            False,
            True,
            8,
        )
        assert lost.header.stamp.sec != 7
        settle(1.0)
        assert probe.count("odrive_status") == 2  # once
        board.publish(heartbeat(1))
        idle = probe.wait_for_messages("odrive_status", 3, 5.0)[2]
        assert not idle.ready and not idle.heartbeat_lost
        wait_for(
            lambda: counts(probe, "odrive_sensor: shoulder").get("decoded") == "2", 10.0, "counts"
        )
        assert counts(probe, "odrive_sensor: shoulder")["ignored"] == "1"
        assert counts(probe, "odrive_sensor: elbow")["ignored"] == "0"
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.parametrize(
    "parameter", ["active_axes:=[3]", "check_period:=0.0", "heartbeat_timeout:=0.0"]
)
def test_bad_parameters_stop_the_node(parameter):
    argv = [str(PROGRAM), "--ros-args", "--params-file", str(CONFIG), "-p", parameter]
    with NodeProcess(argv) as process:
        assert process.wait_exit() not in (None, 0), process.output()
