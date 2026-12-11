"""What the arm actuator nodes do about the e-stop, a stop that has just ended, old commands and
limits. The wrist stands for the base, which shares its code. arm.yaml and a fake CAN driver."""

import math
import os
import signal
import struct

import pytest
from rclpy.duration import Duration
from rover_msgs.msg import ArmCommand, CanFrame, GripperCommand, OdriveStatus, WristCommand
from rover_node_kit.node.topic_names import ESTOP
from rover_test_utils import NodeProcess, Probe, assert_clean_exit, settle, wait_for
from std_msgs.msg import Bool
from test_gripper_node import Board as GripperBoard
from test_gripper_node import node as gripper_node
from test_odrive_node import CONFIG, PAUSE, SENSOR_CONFIG, ODrives, command_line
from test_wrist_node import COMMAND, Orders, node

pytestmark = pytest.mark.ros

STOPPED = bytes([0, 0, 0, 0])
MOVING = bytes([1, 255, 0, 128])  # WristCommand(vel_l=1.0, vel_r=-0.5)
INPUT_VEL = 13


def last(probe):
    sent = probe.sent(COMMAND)
    return bytes(sent[-1].data[:4]) if sent else None


def wrist_probe(**settings):
    probe = Orders("wrist", WristCommand, "wrist_commands")
    probe.estop = probe.create_publisher(Bool, ESTOP, 10)
    return probe, node("wrist_actuator", **settings)


def connect(probe, listening=True):
    probe.connect()
    if listening:
        wait_for(probe.estop.get_subscription_count, 10.0, "a reader of the e-stop")
    probe.commands.publish(WristCommand())  # a zero command unlocks: arm.yaml has no pause_as_zero
    wait_for(lambda: last(probe) == STOPPED, 10.0, "the zero")


@pytest.mark.limit(60)
def test_an_estop_stops_the_wrist_and_its_release_lets_commands_through(ros):
    probe, process = wrist_probe()
    moving = WristCommand(vel_l=1.0, vel_r=-0.5)
    with ros.running(probe), process:
        connect(probe)
        probe.commands.publish(moving)
        wait_for(lambda: last(probe) == MOVING, 10.0, "a command")

        probe.estop.publish(Bool(data=True))  # no command is needed for the stop
        wait_for(lambda: last(probe) == STOPPED, 10.0, "the stop")
        count = len(probe.sent(COMMAND))
        probe.commands.publish(moving)  # a command held down by the operator
        wait_for(lambda: len(probe.sent(COMMAND)) > count, 10.0, "an answer")
        assert last(probe) == STOPPED

        probe.estop.publish(Bool(data=False))
        settle(0.3)
        count = len(probe.sent(COMMAND))
        timer = probe.create_timer(0.05, lambda: probe.commands.publish(moving))  # still held down
        settle(1.0)
        assert len(probe.sent(COMMAND)) == count  # nothing moves by itself after the release
        probe.destroy_timer(timer)
        probe.commands.publish(WristCommand())  # the operator lets go
        settle(0.2)  # the history is one deep: a command right behind it would replace it
        probe.commands.publish(moving)
        wait_for(lambda: last(probe) == MOVING, 10.0, "motion after a zero")


@pytest.mark.limit(60)
def test_obey_estop_false_leaves_the_wrist_alone(ros):
    probe, process = wrist_probe(obey_estop="false")
    with ros.running(probe), process:
        connect(probe, listening=False)  # nobody listens
        probe.estop.publish(Bool(data=True))
        settle(0.3)
        probe.commands.publish(WristCommand(vel_l=1.0, vel_r=-0.5))
        wait_for(lambda: last(probe) == MOVING, 10.0, "a command")
        settle(0.3)
        # the zero of connect, then the command
        assert [bytes(m.data[:4]) for m in probe.sent(COMMAND)] == [STOPPED, MOVING]


@pytest.mark.limit(60)
def test_an_estop_stops_the_gripper_motor_and_keeps_the_servo(ros):
    probe = GripperBoard()
    estop = probe.create_publisher(Bool, ESTOP, 10)
    with ros.running(probe), gripper_node():
        probe.connect()
        wait_for(estop.get_subscription_count, 10.0, "a reader of the e-stop")
        probe.commands.publish(GripperCommand(motor=0.0, servo=0.5))  # a zero command unlocks
        wait_for(lambda: probe.sent(COMMAND), 10.0, "the zero")
        probe.commands.publish(GripperCommand(motor=-1.0, servo=1.0))
        moving = bytes([255, 255, 1])
        wait_for(lambda: moving in [bytes(m.data[:3]) for m in probe.sent(COMMAND)], 10.0, "motion")
        estop.publish(Bool(data=True))
        wait_for(
            lambda: bytes(probe.sent(COMMAND)[-1].data[:3]) == bytes([0, 255, 0]), 10.0, "stop"
        )
        count = len(probe.sent(COMMAND))
        probe.commands.publish(GripperCommand(motor=1.0, servo=-1.0))
        wait_for(lambda: len(probe.sent(COMMAND)) > count, 10.0, "an answer")
        assert {bytes(m.data[:3]) for m in probe.sent(COMMAND)[count:]} == {bytes([0, 255, 0])}


@pytest.mark.limit(90)
def test_an_estop_zeroes_the_odrive_velocity_and_the_motors_stay_powered(ros):
    probe = Probe("odrive_probe")
    tx = ("can/shoulder/tx", "can/elbow/tx")
    for topic in tx:
        probe.listen(topic, CanFrame, 1000)
    commands = probe.create_publisher(ArmCommand, "arm_position_commands", 10)
    estop = probe.create_publisher(Bool, ESTOP, 10)
    odrives = ODrives(probe)
    odrives.state = 8
    moving = ArmCommand(pos_vel=False, vel1=0.5, vel2=-0.5)

    def velocities(topic):
        return [
            struct.unpack("<f", bytes(m.data[:4]))[0]
            for m in probe.messages(topic)
            if m.type == INPUT_VEL
        ]

    argv = [*command_line("actuator", CONFIG), *PAUSE]  # unlocked by a pause
    with ros.running(probe), NodeProcess(argv) as process:
        with NodeProcess(command_line("sensor", SENSOR_CONFIG)):
            wait_for(commands.get_subscription_count, 15.0, "a reader of the commands")
            wait_for(estop.get_subscription_count, 15.0, "a reader of the e-stop")
            commands.publish(moving)  # refused, starts the pause
            settle(1.0)  # the next command comes after a pause, so it goes through

            def moves():
                commands.publish(moving)
                settle(0.2)
                return any(v != 0.0 for v in velocities(tx[0]))

            wait_for(moves, 15.0, "motion")
            estop.publish(Bool(data=True))
            wait_for(lambda: velocities(tx[0])[-1] == 0.0, 10.0, "velocity zero")
            wait_for(lambda: velocities(tx[1])[-1] == 0.0, 10.0, "velocity zero")
            count = len(velocities(tx[0]))
            commands.publish(moving)
            wait_for(lambda: len(velocities(tx[0])) > count, 10.0, "an answer")
            assert set(velocities(tx[0])[count:]) == {0.0}
            assert_clean_exit(process.stop(), process.output())


@pytest.mark.limit(60)
def test_estop_timeout_counts_a_silent_estop_as_engaged(ros):
    probe, process = wrist_probe(estop_timeout=1.0)
    moving = WristCommand(vel_l=1.0, vel_r=-0.5)
    with ros.running(probe), process:
        released = probe.create_timer(0.2, lambda: probe.estop.publish(Bool(data=False)))
        connect(probe)
        probe.commands.publish(moving)
        wait_for(lambda: last(probe) == MOVING, 10.0, "a command")

        probe.destroy_timer(
            released
        )  # the e-stop program is gone: the stop comes without a command
        wait_for(lambda: last(probe) == STOPPED, 10.0, "the stop of a silent e-stop")
        probe.commands.publish(moving)
        settle(0.3)
        assert last(probe) == STOPPED

        released = probe.create_timer(0.2, lambda: probe.estop.publish(Bool(data=False)))
        settle(1.0)
        probe.commands.publish(moving)  # refused: the first command after an e-stop
        settle(1.0)
        probe.commands.publish(moving)  # a pause does not count as a zero
        settle(0.3)
        assert last(probe) == STOPPED
        probe.commands.publish(WristCommand())
        settle(0.2)  # the history is one deep: a command right behind it would replace it
        probe.commands.publish(moving)
        wait_for(lambda: last(probe) == MOVING, 10.0, "motion while the e-stop speaks")
        probe.destroy_timer(released)


@pytest.mark.limit(60)
def test_after_the_start_motion_needs_a_zero_command(ros):
    probe, process = wrist_probe()  # arm.yaml: pause_as_zero 0, no pause counts
    moving = WristCommand(vel_l=1.0, vel_r=-0.5)
    with ros.running(probe), process:
        probe.connect()
        timer = probe.create_timer(0.05, lambda: probe.commands.publish(moving))  # held down
        settle(1.0)
        assert probe.sent(COMMAND) == []
        wait_for(lambda: probe.status()[1].get("refused", "0") != "0", 10.0, "refused commands")
        probe.destroy_timer(timer)
        probe.commands.publish(WristCommand())  # the operator lets go
        settle(0.2)  # the history is one deep: a command right behind it would replace it
        probe.commands.publish(moving)
        wait_for(lambda: last(probe) == MOVING, 10.0, "motion after a zero")


@pytest.mark.limit(60)
def test_a_held_command_that_reaches_a_node_long_after_its_start_is_still_refused(ros):
    probe, process = wrist_probe()  # arm.yaml: pause_as_zero 0, off
    moving = WristCommand(vel_l=1.0, vel_r=-0.5)
    with ros.running(probe), process:
        probe.connect()
        settle(1.5)  # the node has been up for a while: time alone unlocks nothing
        timer = probe.create_timer(0.05, lambda: probe.commands.publish(moving))  # held down
        settle(2.0)
        assert probe.sent(COMMAND) == []
        probe.destroy_timer(timer)
        probe.commands.publish(WristCommand())
        settle(0.2)
        probe.commands.publish(moving)
        wait_for(lambda: last(probe) == MOVING, 10.0, "motion after a zero")


@pytest.mark.limit(60)
def test_a_pause_in_the_commands_lets_motion_start(ros):
    probe, process = wrist_probe(pause_as_zero=0.4)  # the pause, for a config that turns it on
    moving = WristCommand(vel_l=1.0, vel_r=-0.5)
    with ros.running(probe), process:
        probe.connect()
        probe.commands.publish(moving)  # right after the start, held down: refused
        probe.commands.publish(moving)
        settle(0.7)
        assert probe.sent(COMMAND) == [] or last(probe) == MOVING  # the first may count as a pause
        probe.commands.publish(moving)
        wait_for(lambda: last(probe) == MOVING, 10.0, "motion after a pause")


@pytest.mark.limit(60)
def test_require_zero_after_stop_false_sends_at_once(ros):
    probe, process = wrist_probe(require_zero_after_stop="false")
    with ros.running(probe), process:
        probe.connect()
        probe.commands.publish(WristCommand(vel_l=1.0, vel_r=-0.5))
        wait_for(lambda: last(probe) == MOVING if probe.sent(COMMAND) else False, 10.0, "a command")


def stamped(probe, seconds_ago, **fields):
    msg = WristCommand(**fields)
    if seconds_ago is not None:
        msg.header.stamp = (probe.get_clock().now() - Duration(seconds=seconds_ago)).to_msg()
    return msg


@pytest.mark.limit(60)
def test_a_command_older_than_max_command_age_is_refused_but_a_stop_is_not(ros):
    probe, process = wrist_probe()
    with ros.running(probe), process:
        connect(probe)
        count = len(probe.sent(COMMAND))  # connect's zero
        probe.commands.publish(stamped(probe, 2.0, vel_l=1.0, vel_r=-0.5))  # old
        settle(0.3)
        assert len(probe.sent(COMMAND)) == count
        wait_for(lambda: probe.status()[1].get("refused", "0") == "1", 10.0, "the refused command")
        probe.commands.publish(stamped(probe, 0.1, vel_l=1.0, vel_r=-0.5))  # fresh
        wait_for(lambda: last(probe) == MOVING, 10.0, "a fresh command")
        probe.commands.publish(stamped(probe, 2.0))  # an old stop is obeyed
        wait_for(lambda: last(probe) == STOPPED, 10.0, "an old stop")
        probe.commands.publish(stamped(probe, None, vel_l=1.0, vel_r=-0.5))  # no stamp
        wait_for(lambda: last(probe) == MOVING, 10.0, "a command without a stamp")


@pytest.mark.limit(60)
def test_only_the_newest_command_is_taken_after_a_stall(ros):
    probe, process = wrist_probe()
    with ros.running(probe), process:
        connect(probe)
        os.kill(process.proc.pid, signal.SIGSTOP)
        try:
            for step in range(1, 6):  # a stalled node: five commands queue up
                probe.commands.publish(WristCommand(vel_l=step / 10, vel_r=0.0))
            settle(0.3)
        finally:
            os.kill(process.proc.pid, signal.SIGCONT)
        wait_for(lambda: len(probe.sent(COMMAND)) >= 2, 10.0, "a command")
        settle(0.5)
        assert [m.data[1] for m in probe.sent(COMMAND)] == [0, 128]  # connect's zero, then only 0.5


def limited_velocity(ros, setting):
    """The shoulder velocities sent for commands of 0.5 and 100 rad/s, with the setting."""
    probe = Probe("odrive_probe")
    probe.listen("can/shoulder/tx", CanFrame, 1000)
    commands = probe.create_publisher(ArmCommand, "arm_position_commands", 10)
    odrives = ODrives(probe)
    odrives.state = 8
    argv = [*command_line("actuator", CONFIG), *PAUSE, *setting]
    with ros.running(probe), NodeProcess(argv), NodeProcess(command_line("sensor", SENSOR_CONFIG)):
        wait_for(commands.get_subscription_count, 15.0, "a reader of the commands")
        commands.publish(ArmCommand(pos_vel=False, vel1=0.5, vel2=0.0))  # refused, starts the pause
        settle(1.0)
        sent = []
        for speed in (0.5, 100.0):
            for _ in range(60):  # until the arm is ready and it is answered
                commands.publish(ArmCommand(pos_vel=False, vel1=speed, vel2=0.0))
                settle(0.2)
                got = [m for m in probe.messages("can/shoulder/tx") if m.type == INPUT_VEL]
                if got and struct.unpack("<f", bytes(got[-1].data[:4]))[0] != 0.0:
                    break
            else:
                got = [m for m in probe.messages("can/shoulder/tx") if m.type == INPUT_VEL]
            sent.append(struct.unpack("<f", bytes(got[-1].data[:4]))[0] if got else None)
        return sent


@pytest.mark.limit(120)
def test_max_velocity_refuses_a_speed_above_it(ros):
    first, second = limited_velocity(ros, ["-p", "max_velocity:=[1.0,1.0]"])
    assert first == pytest.approx(0.5 * 100 / (2 * math.pi), rel=1e-3)
    assert second == first  # 100 rad/s was refused: the last setpoint stays


@pytest.mark.limit(60)
def test_a_flapping_odrive_says_no_longer_ready_at_most_once_a_second_per_axis(ros):
    probe = Probe("odrive_probe")
    status = probe.create_publisher(OdriveStatus, "odrive_status", 100)
    argv = [*command_line("actuator", CONFIG), "-p", "active_axes:=[1]"]
    with ros.running(probe), NodeProcess(argv) as process:
        wait_for(status.get_subscription_count, 15.0, "the actuator")
        for step in range(40):  # a noisy line: ready, not ready, ready ...
            msg = OdriveStatus(axis="shoulder", axis_state=8 if step % 2 == 0 else 1)
            msg.ready = step % 2 == 0
            msg.header.stamp = probe.get_clock().now().to_msg()
            status.publish(msg)
            settle(0.02)
        settle(0.3)
        assert process.output().count("bldc 1 no longer ready") == 1
