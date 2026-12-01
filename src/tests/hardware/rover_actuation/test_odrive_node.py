"""The ODrive node as a process, with arm.yaml and two fake ODrives behind a fake CAN driver."""

import math
import struct
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rcl_interfaces.srv import ListParameters
from rover_msgs.msg import ArmCommand, CanFrame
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

CONFIG = Path(get_package_share_directory("rover_actuation")) / "config" / "arm.yaml"
AXIS_STATE, CONTROLLER_MODE, INPUT_POS = 7, 11, 12


class Declared:
    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


class ODrives:
    """Sends the heartbeats of the shoulder and elbow while `state` is not None."""

    def __init__(self, probe):
        self.state = None
        self.publishers = {
            node: probe.create_publisher(CanFrame, f"can/rx/{name}", 100)
            for node, name in ((6, "shoulder"), (7, "elbow"))
        }
        probe.create_timer(0.1, self.beat)

    def beat(self):
        if self.state is None:
            return
        for node, publisher in self.publishers.items():
            msg = CanFrame(node_id=node, type=1, length=8)
            msg.data = list(struct.pack("<IBBBB", 0, self.state, 0, 0, 0))
            publisher.publish(msg)


def test_start_commands_and_silence(ros):
    probe = Probe("odrive_probe")
    probe.listen("can/tx", CanFrame, 100)
    commands = probe.create_publisher(ArmCommand, "arm_position_commands", 10)
    odrives = ODrives(probe)
    program = Path(get_package_prefix("rover_actuation")) / "lib" / "rover_actuation"
    argv = [str(program / "odrive_node"), "--ros-args", "--params-file", str(CONFIG)]

    def sent(since=0):
        return [(m.node_id, m.type) for m in probe.messages("can/tx")[since:]]

    command = ArmCommand(pos_vel=True, pos1=math.pi, pos2=0.0, vel1=0.0, vel2=0.0)
    start = [(6, AXIS_STATE), (7, AXIS_STATE), (6, CONTROLLER_MODE), (7, CONTROLLER_MODE)]
    with ros.running(probe), NodeProcess(argv) as process:
        # no heartbeat: the start sequence repeats, commands are dropped
        wait_for(lambda: len(sent()) >= 8, 10.0, "two start sequences")
        assert sent()[:8] == start * 2
        client = probe.create_client(ListParameters, "odrive/list_parameters")
        assert client.wait_for_service(timeout_sec=10.0)
        future = client.call_async(ListParameters.Request())
        wait_for(future.done, 10.0, "the parameter list")
        declared = Declared(future.result().result.names)
        assert unknown_parameters(declared, yaml_parameters(CONFIG, "odrive")) == []
        commands.publish(command)
        settle(0.3)
        assert all(kind in (AXIS_STATE, CONTROLLER_MODE) for _, kind in sent())

        odrives.state = 8
        settle(1.0)
        quiet = len(sent())
        settle(1.2)
        assert sent(quiet) == []  # confirmed: the start sequence stopped

        commands.publish(command)
        wait_for(lambda: len(sent(quiet)) >= 4, 5.0, "the setpoints")
        assert sent(quiet) == [
            (6, CONTROLLER_MODE),
            (6, INPUT_POS),
            (7, CONTROLLER_MODE),
            (7, INPUT_POS),
        ]
        setpoint = probe.messages("can/tx")[quiet + 1]
        assert struct.unpack("<fhh", bytes(setpoint.data)) == (50.0, 0, 0)

        odrives.state = None
        time.sleep(1.0)
        quiet = len(sent())
        commands.publish(command)
        settle(0.3)
        # stale heartbeat: not ready, so no setpoint, only the start sequence being retried
        assert all(frame[1] != INPUT_POS for frame in sent(quiet))
        assert_clean_exit(process.stop(), process.output())
    assert "heartbeat stopped" in process.output()


@pytest.mark.parametrize(
    "parameter",
    [
        "active_axes:=[3]",
        "directions:=[1.0, 0.5]",
        "gear_ratios:=[0.0, 50.0]",
        "input_pos.length:=4",
    ],
)
def test_bad_parameters_stop_the_node(parameter):
    program = Path(get_package_prefix("rover_actuation")) / "lib" / "rover_actuation"
    argv = [
        str(program / "odrive_node"),
        "--ros-args",
        "--params-file",
        str(CONFIG),
        "-p",
        parameter,
    ]
    with NodeProcess(argv) as process:
        assert process.wait_exit() not in (None, 0), process.output()
