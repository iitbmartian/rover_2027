"""WheelBoardEmulator: four states from one joint message, the 200 ms command timeout, health."""

import math

import pytest
from emulator_side import EmulatorSide
from rclpy.parameter import Parameter
from rover_drive_adapter_kit.emulation.wheel_board_emulator import WheelBoardEmulator
from rover_drive_joints.joint_names import JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import settle, wait_for
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.ros

SETTINGS = {
    "update_rate": 100.0,
    "command_timeout": 0.2,
    "health_period": 0.2,
    "feedback_topic": "sim/joint_states",
}


def emulator(**values):
    overrides = [Parameter(k, value=v) for k, v in {**SETTINGS, **values}.items()]
    node = WheelBoardEmulator("emulator", parameter_overrides=overrides)
    node.start_joint_state_ingest()  # a bare emulator reads the simulator only once told to
    return node


def joint_message(probe, angle, speed):
    position = [angle] * 4 + [1.0] * 4  # steering angle, then the drive wheels' angle
    velocity = [0.0] * 4 + [speed] * 4
    return JointStateMsg.make(
        probe.get_clock().now().to_msg(), JOINTS, position=position, velocity=velocity
    )


def test_one_joint_message_gives_a_state_for_each_of_the_four_wheels(ros):
    node, side = emulator(), EmulatorSide("board_side")
    joints = side.probe.create_publisher(JointState, "sim/joint_states", 10)
    with ros.running(node, side.probe):
        wait_for(lambda: joints.get_subscription_count(), 10, "the emulator")
        joints.publish(joint_message(side.probe, 0.3, 4.0))
        wait_for(side.all_states, 10, "a state of every wheel")
        states = [side.states(w)[0] for w in WHEELS]
    assert [s.board for s in states] == list(WHEELS)
    turn = 2.0 * math.pi
    assert [s.motor1.magnet for s in states] == [round(0.3 / turn * 4096)] * 4
    assert [s.motor1.encoder for s in states] == [round(0.3 / turn * 16128)] * 4
    assert [s.motor2.encoder for s in states] == [round(1.0 / turn * 10562)] * 4
    assert all(math.isnan(s.motor1.angle) and math.isnan(s.motor2.velocity) for s in states)
    assert len({(s.header.stamp.sec, s.header.stamp.nanosec) for s in states}) == 1
    assert all(math.isnan(s.motor2.current) and s.motor1.limit2 == 0 for s in states)


def test_every_board_is_ready_and_reports_again(ros):
    node, side = emulator(), EmulatorSide("board_side")
    with ros.running(node, side.probe):
        wait_for(lambda: all(len(side.health(w)) >= 1 for w in WHEELS), 10, "health")
        stamps = {w: side.health(w)[-1].header.stamp.nanosec for w in WHEELS}
        wait_for(lambda: side.health("fl")[-1].header.stamp.nanosec != stamps["fl"], 5, "a report")
        reports = [side.health(w)[-1] for w in WHEELS]
    assert [r.board for r in reports] == list(WHEELS)
    assert all(r.ready and r.reason == "" for r in reports)


def test_a_command_counts_for_the_timeout_and_then_is_zero(ros):
    node, side = emulator(), EmulatorSide("board_side")
    with ros.running(node, side.probe):
        wait_for(side.peers, 10, "the emulator")
        side.send(steer=0.4, drive=-0.6)
        wait_for(lambda: node.duties()["fl_drive"] == -0.6, 5, "the duty")
        assert node.duties()["fl_steer"] == 0.4
        wait_for(lambda: node.duties()["fl_drive"] == 0.0, 5, "the duty to time out")


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_a_duty_that_is_not_finite_counts_as_zero(ros, bad):
    node, side = emulator(), EmulatorSide("board_side")
    with ros.running(node, side.probe):
        wait_for(side.peers, 10, "the emulator")
        side.send(steer=bad, drive=bad)
        wait_for(lambda: len(node._duty_time) == len(WHEELS), 5, "the commands")
        assert set(node.duties().values()) == {0.0}


def test_a_duty_beyond_one_is_limited(ros):
    node, side = emulator(), EmulatorSide("board_side")
    with ros.running(node, side.probe):
        wait_for(side.peers, 10, "the emulator")
        side.send(steer=5.0, drive=-5.0)
        wait_for(lambda: node.duties()["fl_drive"] == -1.0, 5, "the duty")
        assert node.duties()["fl_steer"] == 1.0


@pytest.mark.parametrize("old", ["effort_timeout", "deadband", "max_duty", "source_timeout"])
def test_a_setting_that_moved_to_wheel_boards_is_refused(ros, old):
    with pytest.raises(ValueError, match=f"{old}.*wheel_boards"):
        emulator(**{old: 0.1})


@pytest.mark.parametrize("bad", [1e308, -1e308, 1e30])
def test_an_absurd_joint_value_is_not_passed_on(ros, bad):
    node, side = emulator(), EmulatorSide("board_side")
    joints = side.probe.create_publisher(JointState, "sim/joint_states", 10)
    with ros.running(node, side.probe):
        wait_for(lambda: joints.get_subscription_count(), 10, "the emulator")
        joints.publish(joint_message(side.probe, bad, bad))
        settle(0.5)
        assert not any(side.states(w) for w in WHEELS)
