"""The Unity adapter: joint states from Unity's joints, the effort array from the efforts,
setpoint mode, the effort timeout and the exit."""

import math
import signal
from contextlib import contextmanager
from pathlib import Path

import pytest
from adapter_side import AdapterSide
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rover_drive_joints.joint_names import JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_node_kit.values.wheels import WHEELS
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    file_overrides,
    wait_for,
)
from rover_unity.drive.unity_drive_node import UnityDriveNode
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

pytestmark = pytest.mark.ros

SCRIPT = str(Path(get_package_prefix("rover_unity")) / "lib" / "rover_unity" / "unity_adapter.py")
EFFORT = "unity/effort_cmd"


SETTINGS = Path(get_package_share_directory("rover_unity")) / "config/unity_drive.yaml"


def parameters(**values):
    return file_overrides("unity_adapter", SETTINGS, **values)


@contextmanager
def rig(ros, **overrides):
    node = UnityDriveNode(parameter_overrides=parameters(**overrides))
    side = AdapterSide("unity_side")
    side.probe.listen(EFFORT, Float64MultiArray)
    joints = side.probe.create_publisher(JointState, "unity/joint_states", 10)
    with ros.running(node, side.probe):
        wait_for(lambda: joints.get_subscription_count() and side.peers(), 10, "peers")
        yield node, side, joints


def keep_sending(side, joints, duties=None, angle=0.5, speed=2.0):
    """Unity's joints at 50 Hz, and the efforts: duties is eight values in the order of JOINTS."""
    probe = side.probe

    def send():
        stamp = probe.get_clock().now().to_msg()
        position = [angle] * 4 + [0.0] * 4
        velocity = [0.0] * 4 + [speed] * 4
        joints.publish(JointStateMsg.make(stamp, JOINTS, position=position, velocity=velocity))
        if duties is not None:
            effort = JointState(name=list(JOINTS), effort=[float(v) for v in duties])
            effort.header.stamp = stamp
            side.effort.publish(effort)

    return probe.create_timer(0.02, send)


def test_the_joint_states_come_from_one_joint_message(ros):
    with rig(ros) as (_node, side, joints):
        keep_sending(side, joints, angle=0.4, speed=3.0)
        wait_for(side.published, 10, "joint states")
        pos, vel = side.latest()
    assert [pos[f"{w}_steer"] for w in WHEELS] == pytest.approx([0.4] * 4)
    assert [vel[f"{w}_drive"] for w in WHEELS] == pytest.approx([3.0] * 4)


def test_duties_go_to_unity_steering_first_each_in_the_order_of_the_wheels(ros):
    values = [0.1, 0.2, 0.3, 0.4, -0.1, -0.2, -0.3, -0.4]
    with rig(ros) as (_node, side, joints):
        keep_sending(side, joints, values)
        wait_for(lambda: side.probe.count(EFFORT) and any(side.probe.data(EFFORT)[-1]), 10, "u")
        sent = side.probe.data(EFFORT)[-1]
    assert sent == pytest.approx(values)


def test_the_command_order_sets_the_order_of_the_wheels(ros):
    values = [0.1, 0.2, 0.3, 0.4, -0.1, -0.2, -0.3, -0.4]
    with rig(ros, command_order=["br", "bl", "fr", "fl"]) as (_node, side, joints):
        keep_sending(side, joints, values)
        wait_for(lambda: side.probe.count(EFFORT) and any(side.probe.data(EFFORT)[-1]), 10, "u")
        sent = side.probe.data(EFFORT)[-1]
    assert sent == pytest.approx([0.4, 0.3, 0.2, 0.1, -0.4, -0.3, -0.2, -0.1])


def test_setpoint_mode_ignores_the_duties_and_still_publishes_the_states(ros):
    with rig(ros, publish_effort=False) as (_node, side, joints):
        keep_sending(side, joints, [0.5] * 8)
        wait_for(lambda: len(side.joint_states()) > 10, 10, "joint states")
        assert side.probe.count(EFFORT) == 0


def test_the_duty_goes_to_zero_after_the_effort_timeout(ros):
    with rig(ros, effort_timeout=0.2) as (_node, side, joints):
        timer = keep_sending(side, joints, [0.5] * 8)
        wait_for(lambda: side.probe.count(EFFORT) and any(side.probe.data(EFFORT)[-1]), 10, "u")
        side.probe.destroy_timer(timer)
        keep_sending(side, joints, duties=None)
        wait_for(lambda: side.probe.data(EFFORT)[-1] == [0.0] * 8, 5, "zero effort")


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_a_duty_that_is_not_finite_gives_no_effort(ros, bad):
    with rig(ros) as (_node, side, joints):
        keep_sending(side, joints, [bad] * 8)
        wait_for(lambda: side.probe.count(EFFORT) > 20, 10, "commands")
        rows = side.probe.data(EFFORT)
    assert all(v == 0.0 for row in rows for v in row)


def test_a_value_that_is_not_finite_gives_no_state(ros):
    with rig(ros) as (_node, side, joints):
        keep_sending(side, joints, [0.0] * 8, angle=math.nan, speed=math.nan)
        wait_for(lambda: side.probe.count(EFFORT) > 20, 10, "commands")
        assert not side.joint_states()


@pytest.mark.parametrize(
    "name,value",
    [("update_rate", 0.0), ("command_order", ["fl", "fl", "bl", "br"]), ("effort_timeout", 0.0)],
)
def test_bad_parameters_are_refused_by_name(ros, name, value):
    with pytest.raises(ValueError, match=name):
        UnityDriveNode(parameter_overrides=parameters(**{name: value}))


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_the_program_sends_zero_effort_and_exits_cleanly(ros, sig):
    probe = Probe("unity_side")
    probe.listen(EFFORT, Float64MultiArray, 100)
    command = [SCRIPT, "--ros-args", "--params-file", str(SETTINGS)]
    with ros.running(probe), NodeProcess(command) as node:
        wait_for(lambda: probe.count(EFFORT) > 5, 40, "commands")
        code = node.stop(sig)
        last = probe.data(EFFORT)[-1]
    assert_clean_exit(code, node.output())
    assert last == [0.0] * 8
