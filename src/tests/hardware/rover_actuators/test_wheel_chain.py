"""can_hardware.launch.py as real processes between fake boards on vcan0 and ROS topics."""

import os
import signal
import sys
import time
from contextlib import contextmanager
from pathlib import Path

import pytest
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rover_msgs.msg import DriveCommand, WheelEncoders
from rover_msgs.srv import CanBoards
from rover_test_utils import NodeProcess, Probe, settle, wait_for
from wheel_common import (
    DRIVE,
    HEARTBEAT,
    MOTOR,
    NODES,
    REPLY,
    SENSOR,
    STEER,
    answer,
    command,
    motor,
    sensor,
)

# the fake boards of the driver's tests
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "rover_can"))
from can_boards import Boards, can_id, require_bus  # noqa: E402

pytestmark = pytest.mark.ros

LAUNCH = ["ros2", "launch", "rover_bringup", "can_hardware.launch.py", "channel:=vcan0"]


class WheelBoards(Boards):
    """Fake boards that also answer the heartbeat."""

    def __init__(self):
        super().__init__()
        self.answered = 0

    def reply_to_heartbeats(self):
        beats = [(i, d) for _, i, d in list(self.rows) if i & 31 == HEARTBEAT and i >> 5 <= 4]
        for ident, data in beats[self.answered :]:
            self.send(can_id(ident >> 5, REPLY), answer(data))
        self.answered = len(beats)


@pytest.fixture
def boards():
    require_bus()
    fake = WheelBoards()
    yield fake
    fake.close()


def listen(probe):
    for name in NODES:
        probe.listen(f"encoder_data_{name.upper()}", WheelEncoders, 5000)
    probe.listen("diagnostics", DiagnosticArray, 100)


def flowing(probe, boards):
    """Send from every wheel until each has been heard, then forget those messages."""

    def heard():
        for node in NODES.values():
            boards.send(can_id(node, MOTOR), motor(0, 0))
        time.sleep(0.05)
        return all(probe.count(f"encoder_data_{n.upper()}") for n in NODES)

    wait_for(heard, 20.0, "encoder data of every wheel")
    settle(0.3)
    probe.rx.clear()


@contextmanager
def chain(ros, probe, *arguments):
    command_pub = probe.create_publisher(DriveCommand, "drive_command", 1)
    with ros.running(probe), NodeProcess([*LAUNCH, *arguments]) as launch:
        wait_for(lambda: command_pub.get_subscription_count() > 0, 20.0, "the wheel actuator")
        yield launch, command_pub
        launch.stop(signal.SIGINT, 20.0)


@pytest.mark.limit(90)
@pytest.mark.parametrize("composed", ["true", "false"])
def test_no_sample_is_lost_and_commands_reach_the_bus(ros, boards, composed):
    count = 2000  # frames per wheel, motor and sensor in turn
    probe = Probe()
    listen(probe)
    with chain(ros, probe, f"composed:={composed}") as (launch, command_pub):
        flowing(probe, boards)
        start = time.monotonic()
        for i in range(count):
            for node in NODES.values():
                if i % 2:
                    boards.send(can_id(node, SENSOR), sensor(i, -i))
                else:
                    boards.send(can_id(node, MOTOR), motor(1, i))
            time.sleep(max(0.0, start + i * 0.001 - time.monotonic()))  # about 4000 frames/s
        rate = len(NODES) * count / (time.monotonic() - start)
        topics = [f"encoder_data_{n.upper()}" for n in NODES]
        wait_for(
            lambda: all(probe.count(t) >= count for t in topics),
            20.0,
            f"{count} samples per wheel, got { {t: probe.count(t) for t in topics} }",
        )
        for topic in topics:
            got = [m.steer_mag if m.has_sensor else m.drive_quad for m in probe.messages(topic)]
            assert got == list(range(count)), topic
            stamps = [(m.header.stamp.sec, m.header.stamp.nanosec) for m in probe.messages(topic)]
            assert stamps == sorted(stamps) and stamps[0][0] > 0
        print(f"composed={composed}: {len(NODES) * count} frames at {rate:.0f}/s, none lost")

        since = time.monotonic()
        command_pub.publish(command())
        drives = ([1, 10], [0, 20], [1, 30], [0, 40])
        steers = ([0, 50], [1, 60], [0, 70], [1, 80])
        for node, drive, steer in zip(NODES.values(), drives, steers, strict=True):
            boards.wait_for_frame(can_id(node, DRIVE), bytes(drive), since)
            boards.wait_for_frame(can_id(node, STEER), bytes(steer), since)
        # the command stops: the driver's safe frame
        boards.wait_for_frame(can_id(1, DRIVE), bytes(2), since)

        def healthy():
            boards.reply_to_heartbeats()
            latest = {s.name: s.level for m in probe.messages("diagnostics") for s in m.status}
            return all(
                latest.get(f"{node}: {n}") == DiagnosticStatus.OK
                for n in NODES
                for node in ("wheel_sensor", "wheel_actuator", "can_manager")
            )

        wait_for(healthy, 15.0, "every wheel board reported ok")
        assert launch.alive(), launch.output()


@pytest.mark.limit(90)
def test_boards_left_off_at_launch_are_left_alone_until_started(ros, boards):
    probe = Probe()
    listen(probe)
    client = probe.create_client(CanBoards, "can_bus/set_boards")
    since = time.monotonic()
    with chain(ros, probe, "boards:=fr,fl", "manager:=false") as (launch, command_pub):
        flowing_from = ("fr", "fl")

        def heard():
            for name in flowing_from:
                boards.send(can_id(NODES[name], MOTOR), motor(0, 0))
            time.sleep(0.05)
            return all(probe.count(f"encoder_data_{n.upper()}") for n in flowing_from)

        wait_for(heard, 20.0, "encoder data of fr and fl")
        command_pub.publish(command())
        boards.wait_for_frame(can_id(1, DRIVE), bytes([1, 10]), since)
        settle(0.5)
        assert {i >> 5 for _, i, _ in list(boards.rows)} == {1, 2}

        def refused():
            rows = [s for m in probe.messages("diagnostics") for s in m.status]
            return {
                s.name: {v.key: v.value for v in s.values}["refused"]
                for s in rows
                if s.name.startswith("wheel_actuator: ")
            }

        # without the manager there is no report, so no command is counted
        probe.rx["diagnostics"].clear()
        wait_for(lambda: len(refused()) == 4, 5.0, "the actuator's diagnostics")
        assert set(refused().values()) == {"0"}, refused()

        wait_for(client.service_is_ready, 10.0, "can_bus/set_boards")
        future = client.call_async(CanBoards.Request(boards=["br", "bl"], enable=True))
        wait_for(future.done, 5.0, "can_bus/set_boards")
        assert future.result().success, future.result().message
        wait_for(
            lambda: {i >> 5 for _, i, _ in list(boards.rows)} == {1, 2, 3, 4},
            20.0,
            "frames to every wheel",
        )
        assert launch.alive(), launch.output()


def container_of(launch):
    """Pid of the component container among the processes the launch started."""
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            if os.getpgid(int(entry.name)) != launch.proc.pid:
                continue
            argv = (entry / "cmdline").read_bytes().split(b"\0")
        except OSError:
            continue
        if argv[0].endswith(b"component_container"):
            return int(entry.name)
    return None


@pytest.mark.limit(90)
def test_a_killed_container_comes_back_with_every_decoder(ros, boards):
    probe = Probe()
    listen(probe)
    with chain(ros, probe) as (launch, command_pub):
        flowing(probe, boards)
        first = container_of(launch)
        assert first, launch.output()
        os.kill(first, signal.SIGKILL)
        wait_for(lambda: container_of(launch) not in (None, first), 20.0, "a new container")
        since = time.monotonic()
        # motors at zero again, and the whole chain works
        boards.wait_for_frame(can_id(1, DRIVE), bytes(2), since, 20.0)
        wait_for(lambda: command_pub.get_subscription_count() > 0, 20.0, "the wheel actuator")
        probe.rx.clear()
        flowing(probe, boards)

        def commanded():
            command_pub.publish(command())
            time.sleep(0.1)
            return [d for _, d in boards.frames(can_id(1, DRIVE), since) if d == bytes([1, 10])]

        wait_for(commanded, 15.0, "drive_command on the bus again")
        plugins = ("WheelSensorNode", "WheelActuatorNode", "WristSensorNode", "WristActuatorNode")
        plugins += (
            "BaseSensorNode",
            "BaseActuatorNode",
            "GripperSensorNode",
            "GripperActuatorNode",
        )
        plugins += ("OdriveSensorNode", "OdriveActuatorNode", "CanBusNode")
        for plugin in plugins:
            lines = launch.output().splitlines()
            loads = [x for x in lines if "Instantiate" in x and f"{plugin}>" in x]
            assert len(loads) == 2, (plugin, loads)
