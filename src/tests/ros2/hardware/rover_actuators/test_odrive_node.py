"""odrive_sensor and odrive_actuator as processes, with their arm.yaml and two fake ODrives behind a
fake CAN driver."""

import math
import struct
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from configs_values import full
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import ListParameters
from rclpy.duration import Duration
from rover_msgs.msg import ArmCommand, CanFrame, OdriveStatus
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
SENSOR_CONFIG = full(Path(get_package_share_directory("rover_sensors")) / "config" / "arm.yaml")
AXIS_STATE, CONTROLLER_MODE, INPUT_POS = 7, 11, 12
# arm.yaml has pause_as_zero off; these tests unlock the ODrives with a pause instead of a zero
PAUSE = ["-p", "pause_as_zero:=0.5"]


class Declared:
    def __init__(self, names):
        self.names = names

    def get_parameters_by_prefix(self, prefix):
        return dict.fromkeys(self.names)


class ODrives:
    """Sends the heartbeats of the shoulder and elbow while `state` is not None."""

    def __init__(self, probe):
        self.clock = probe.get_clock()
        self.state = None
        self.publishers = {
            node: probe.create_publisher(CanFrame, f"can/{name}/rx", 100)
            for node, name in ((6, "shoulder"), (7, "elbow"))
        }
        probe.create_timer(0.1, self.beat)

    def beat(self):
        if self.state is None:
            return
        for node, publisher in self.publishers.items():
            msg = CanFrame(node_id=node, type=1, length=8)
            msg.header.stamp = self.clock.now().to_msg()  # as the driver does
            msg.data = list(struct.pack("<IBBBB", 0, self.state, 0, 0, 0))
            publisher.publish(msg)


def command_line(half, config):
    program = Path(get_package_prefix(f"rover_{half}s")) / "lib" / f"rover_{half}s"
    argv = [str(program / f"odrive_{half}_node"), "--ros-args", "--params-file", str(config)]
    # no estop node runs beside these tests: the watchdog of a silent e-stop has its own
    return argv + (["-p", "estop_timeout:=0.0"] if half == "actuator" else [])


def board_counts(probe, board, half="actuator"):
    name = f"odrive_{half}: {board}"
    rows = [s for m in probe.messages("diagnostics") for s in m.status if s.name == name]
    return {v.key: v.value for v in rows[-1].values} if rows else {}


def test_start_commands_and_silence(ros):
    probe = Probe("odrive_probe")
    # one topic per board: a frame on the wrong one would be refused by the driver
    tx = {6: "can/shoulder/tx", 7: "can/elbow/tx"}
    for topic in tx.values():
        probe.listen(topic, CanFrame, 100)
    probe.listen("diagnostics", DiagnosticArray, 100)
    commands = probe.create_publisher(ArmCommand, "arm_position_commands", 10)
    odrives = ODrives(probe)
    argv = [*command_line("actuator", CONFIG), *PAUSE]
    sensor_argv = command_line("sensor", SENSOR_CONFIG)

    def sent(since=None):
        """(node, type) of the frames of each board, in order; since is a count per board."""
        since = since or {6: 0, 7: 0}
        for node, topic in tx.items():
            assert {m.node_id for m in probe.messages(topic)} <= {node}  # its own board's topic
        return {n: [m.type for m in probe.messages(t)[since[n] :]] for n, t in tx.items()}

    def total(since=None):
        return sum(len(kinds) for kinds in sent(since).values())

    def counts():
        return {n: len(probe.messages(t)) for n, t in tx.items()}

    command = ArmCommand(pos_vel=True, pos1=math.pi, pos2=0.0, vel1=0.0, vel2=0.0)
    start = [AXIS_STATE, CONTROLLER_MODE]
    with ros.running(probe), NodeProcess(argv) as process, NodeProcess(sensor_argv):
        # no heartbeat: the start sequence repeats, commands are dropped
        wait_for(lambda: total() >= 8, 10.0, "two start sequences")
        assert all(kinds[:4] == start * 2 for kinds in sent().values())
        client = probe.create_client(ListParameters, "odrive_actuator/list_parameters")
        assert client.wait_for_service(timeout_sec=10.0)
        future = client.call_async(ListParameters.Request())
        wait_for(future.done, 10.0, "the parameter list")
        declared = Declared(future.result().result.names)
        assert unknown_parameters(declared, yaml_parameters(CONFIG, "odrive_actuator")) == []
        wait_for(odrives.publishers[6].get_subscription_count, 10.0, "the reading side")
        commands.publish(command)
        settle(0.3)
        assert all(k in (AXIS_STATE, CONTROLLER_MODE) for ks in sent().values() for k in ks)

        # not ready: the command is refused, once on each board
        shoulder = lambda: board_counts(probe, "shoulder")  # noqa: E731
        wait_for(lambda: shoulder().get("refused") == "1", 10.0, "a refused command")
        assert board_counts(probe, "elbow")["refused"] == "1"
        short = CanFrame(node_id=6, type=1, length=3)  # heartbeat is 6 bytes
        odrives.publishers[6].publish(short)
        read = lambda board: board_counts(probe, board, "sensor")  # noqa: E731
        wait_for(lambda: read("shoulder").get("ignored") == "1", 10.0, "an ignored frame")
        assert read("shoulder")["board"] == "shoulder"
        assert read("elbow")["ignored"] == "0"

        odrives.state = 8
        wait_for(lambda: int(read("elbow")["decoded"]) >= 2, 10.0, "decoded heartbeats")
        settle(1.0)
        quiet = counts()
        settle(1.2)
        assert total(quiet) == 0  # confirmed: the start sequence stopped

        commands.publish(command)
        wait_for(lambda: total(quiet) >= 4, 5.0, "the setpoints")
        assert sent(quiet) == {6: [CONTROLLER_MODE, INPUT_POS], 7: [CONTROLLER_MODE, INPUT_POS]}
        setpoint = probe.messages(tx[6])[quiet[6] + 1]
        assert struct.unpack("<fhh", bytes(setpoint.data)) == (50.0, 0, 0)

        odrives.state = None
        time.sleep(1.0)
        quiet = counts()
        commands.publish(command)
        settle(0.3)
        # stale heartbeat: not ready, so no setpoint, only the start sequence being retried
        assert all(INPUT_POS not in kinds for kinds in sent(quiet).values())
        assert "heartbeat stopped" in process.output()

        assert_clean_exit(process.stop(), process.output())
    assert "heartbeat stopped" in process.output()


def test_a_reading_side_that_dies_makes_the_axes_not_ready(ros):
    probe = Probe("odrive_probe")
    tx = ("can/shoulder/tx", "can/elbow/tx")
    for topic in tx:
        probe.listen(topic, CanFrame, 100)
    commands = probe.create_publisher(ArmCommand, "arm_position_commands", 10)
    odrives = ODrives(probe)
    odrives.state = 8
    command = ArmCommand(pos_vel=True, pos1=1.0)

    def since(counts):
        """The types sent to each board after counts of its frames."""
        return [[m.type for m in probe.messages(t)[n:]] for t, n in zip(tx, counts, strict=True)]

    def counts():
        return [len(probe.messages(t)) for t in tx]

    argv = [*command_line("actuator", CONFIG), *PAUSE]
    with ros.running(probe), NodeProcess(argv) as process:
        with NodeProcess(command_line("sensor", SENSOR_CONFIG)) as sensor:
            wait_for(commands.get_subscription_count, 15.0, "a reader of the commands")
            commands.publish(command)  # refused, starts the pause
            settle(1.0)  # the next command comes after a pause, so it goes through

            def commanded():
                before = counts()
                commands.publish(command)
                settle(0.2)
                return all(INPUT_POS in kinds for kinds in since(before))

            wait_for(commanded, 15.0, "ready")
            assert_clean_exit(sensor.stop(), sensor.output())
        # the ODrives still send their heartbeats, nobody reads them
        time.sleep(1.0)
        before = counts()
        commands.publish(command)
        settle(0.8)
        assert all(INPUT_POS not in kinds for kinds in since(before))
        assert all(AXIS_STATE in kinds for kinds in since(before))  # started again
        assert_clean_exit(process.stop(), process.output())
    assert process.output().count("no longer ready, heartbeat stopped") == 2


def test_an_old_status_does_not_count_and_a_mismatch_of_the_files_is_said(ros):
    probe = Probe("odrive_probe")
    probe.listen("can/shoulder/tx", CanFrame, 100)
    status = probe.create_publisher(OdriveStatus, "odrive_status", 100)
    commands = probe.create_publisher(ArmCommand, "arm_position_commands", 10)

    def say(axis, age):
        msg = OdriveStatus(axis=axis, axis_state=8, ready=True)
        past = probe.get_clock().now() - Duration(seconds=age)
        msg.header.stamp = past.to_msg()
        status.publish(msg)

    def setpoints():
        return [m for m in probe.messages("can/shoulder/tx") if m.type == INPUT_POS]

    argv = [*command_line("actuator", CONFIG), *PAUSE, "-p", "active_axes:=[1]"]
    with ros.running(probe), NodeProcess(argv) as process:
        wait_for(status.get_subscription_count, 15.0, "the actuator")
        wait_for(commands.get_subscription_count, 10.0, "the actuator")
        unheard = "no /odrive_status for active axis 'shoulder'"
        wait_for(lambda: unheard in process.output(), 10.0, "the warning of the silence")
        say("elbow", 0.0)  # active on the reading side only
        wait_for(lambda: "names axis 'elbow'" in process.output(), 10.0, "the unknown axis")
        commands.publish(ArmCommand(pos_vel=True, pos1=1.0))  # starts the pause
        settle(1.0)
        for _ in range(5):  # what queued up while the process stood still
            say("shoulder", 2.0)
            settle(0.05)
            commands.publish(ArmCommand(pos_vel=True, pos1=1.0))
        settle(0.3)
        assert setpoints() == []
        assert "does not count as fresh" in process.output()

        def commanded():
            say("shoulder", 0.0)
            settle(0.05)
            commands.publish(ArmCommand(pos_vel=True, pos1=1.0))
            settle(0.05)
            return setpoints()

        wait_for(commanded, 10.0, "a setpoint after a fresh status")
        assert process.output().count(unheard) == 1
        assert_clean_exit(process.stop(), process.output())


@pytest.mark.parametrize(
    "parameter",
    [
        "active_axes:=[3]",
        "shoulder.invert:=1.0",
        "gear_ratios:=[0.0, 50.0]",
        "input_pos.length:=4",
        "class:=wrist",  # the file of another board node
    ],
)
def test_bad_parameters_stop_the_node(parameter):
    argv = [*command_line("actuator", CONFIG), "-p", parameter]
    with NodeProcess(argv) as process:
        assert process.wait_exit() not in (None, 0), process.output()
