"""What the ODrive actuator nodes do about the brake, a flapping axis and limits. The wrist and the
link base are commanded by arm_boards and their board nodes, tested with them. arm.yaml and a fake
CAN driver."""

import math
import struct

import pytest
from rover_msgs.msg import ArmCommand, OdriveStatus
from rover_node_kit.node.topic_names import BRAKE
from rover_test_utils import Probe, assert_clean_exit, settle, wait_for
from std_msgs.msg import Bool
from test_odrive_node import Arm
from test_odrive_node import node as odrive_node

pytestmark = pytest.mark.ros

INPUT_VEL = 13


@pytest.mark.limit(90)
def test_a_brake_zeroes_the_odrive_velocity_and_the_motors_stay_powered(ros):
    probe = Arm()
    brake = probe.create_publisher(Bool, BRAKE, 10)
    probe.ready = {"shoulder"}
    moving = ArmCommand(pos_vel=False, vel1=0.5, vel2=-0.5)

    def velocities():
        return [
            struct.unpack("<f", bytes(m.data[:4]))[0] for m in probe.sent("shoulder", INPUT_VEL)
        ]

    with ros.running(probe), odrive_node("shoulder") as process:
        wait_for(probe.commands.get_subscription_count, 15.0, "a reader of the commands")
        wait_for(brake.get_subscription_count, 15.0, "a reader of the brake")
        settle(1.0)  # ready

        def moves():
            probe.command(pos_vel=False, vel1=0.5, vel2=-0.5)  # a zero unlocks, then motion
            return any(v != 0.0 for v in velocities())

        wait_for(moves, 15.0, "motion")
        brake.publish(Bool(data=True))
        wait_for(lambda: velocities()[-1] == 0.0, 10.0, "velocity zero")
        count = len(velocities())
        probe.commands.publish(moving)
        wait_for(lambda: len(velocities()) > count, 10.0, "an answer")
        assert set(velocities()[count:]) == {0.0}
        assert_clean_exit(process.stop(), process.output())


def limited_velocity(ros, setting):
    """The shoulder velocities sent for commands of 0.5 and 100 rad/s, with the setting."""
    probe = Arm()
    probe.ready = {"shoulder"}
    with ros.running(probe), odrive_node("shoulder", **setting):
        wait_for(probe.commands.get_subscription_count, 15.0, "a reader of the commands")
        settle(1.0)
        probe.commands.publish(ArmCommand())  # a zero unlocks
        settle(0.3)
        sent = []
        for speed in (0.5, 100.0):
            for _ in range(60):  # until the axis is ready and it is answered
                probe.commands.publish(ArmCommand(pos_vel=False, vel1=speed, vel2=0.0))
                settle(0.2)
                got = probe.sent("shoulder", INPUT_VEL)
                if got and struct.unpack("<f", bytes(got[-1].data[:4]))[0] != 0.0:
                    break
            else:
                got = probe.sent("shoulder", INPUT_VEL)
            sent.append(struct.unpack("<f", bytes(got[-1].data[:4]))[0] if got else None)
        return sent


@pytest.mark.limit(120)
def test_max_velocity_refuses_a_speed_above_it(ros):
    first, second = limited_velocity(ros, {"shoulder.max_velocity": 1.0})
    assert first == pytest.approx(0.5 * 100 / (2 * math.pi), rel=1e-3)
    assert second == first  # 100 rad/s was refused: the last setpoint stays


@pytest.mark.limit(60)
def test_a_flapping_odrive_says_no_longer_ready_at_most_once_a_second(ros):
    probe = Probe("odrive_probe")
    status = probe.create_publisher(OdriveStatus, "hw/arm/shoulder/odrive_status", 100)
    with ros.running(probe), odrive_node("shoulder") as process:
        wait_for(status.get_subscription_count, 15.0, "the actuator")
        for step in range(40):  # a noisy line: ready, not ready, ready ...
            msg = OdriveStatus(axis="shoulder", axis_state=8 if step % 2 == 0 else 1)
            msg.ready = step % 2 == 0
            msg.header.stamp = probe.get_clock().now().to_msg()
            status.publish(msg)
            settle(0.02)
        settle(0.3)
        assert process.output().count("shoulder no longer ready") == 1
