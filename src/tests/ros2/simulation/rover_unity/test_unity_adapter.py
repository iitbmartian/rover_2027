"""The Unity adapter: feedback from Unity's joints, the effort array, the watchdog and the exit."""

import math
import signal
from contextlib import contextmanager
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rover_drive_joints.joint_names import JOINTS
from rover_drive_joints.messages.joint_state_msg import JointStateMsg
from rover_drive_joints.messages.wheel_feedback_msg import WheelFeedbackMsg
from rover_msgs.msg import WheelFeedback
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import (
    NodeProcess,
    Probe,
    assert_clean_exit,
    file_overrides,
    settle,
    wait_for,
)
from rover_unity.drive.unity_drive_node import UnityDriveNode
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

pytestmark = pytest.mark.ros

SCRIPT = str(Path(get_package_prefix("rover_unity")) / "lib" / "rover_unity" / "unity_adapter.py")
EFFORT = "unity/effort_cmd"


SETTINGS = Path(get_package_share_directory("rover_unity")) / "config/unity_drive.yaml"


def parameters(**values):
    return file_overrides("unity_adapter", SETTINGS, **values)


def effort_message(values):
    return JointState(name=list(JOINTS), effort=list(values))


@contextmanager
def rig(ros, **overrides):
    node = UnityDriveNode(parameter_overrides=parameters(**overrides))
    probe = Probe("unity_side")
    probe.listen(EFFORT, Float64MultiArray)
    probe.listen("mobility/wheel_feedback", WheelFeedback)
    probe.listen("mobility/joint_states", JointState)
    joints = probe.create_publisher(JointState, "unity/joint_states", 10)
    effort = probe.create_publisher(JointState, "mobility/effort_cmd", 10)
    with ros.running(node, probe):
        wait_for(
            lambda: joints.get_subscription_count() and effort.get_subscription_count(), 10, "peers"
        )
        yield node, probe, joints, effort


def keep_sending(probe, joints, effort, values=None, angle=0.5, speed=2.0):
    def send():
        stamp = probe.get_clock().now().to_msg()
        position = [angle] * 4 + [0.0] * 4
        velocity = [0.0] * 4 + [speed] * 4
        joints.publish(JointStateMsg.make(stamp, JOINTS, position=position, velocity=velocity))
        if values is not None:
            effort.publish(effort_message(values))

    return probe.create_timer(0.02, send)


def test_feedback_is_the_joints_of_unity_as_they_come(ros):
    with rig(ros) as (_node, probe, joints, effort):
        keep_sending(probe, joints, effort, angle=0.4, speed=3.0)
        wait_for(lambda: probe.count("mobility/wheel_feedback") > 3, 10, "feedback")
        message = probe.messages("mobility/wheel_feedback")[-1]
        mirror = probe.messages("mobility/joint_states")[-1]
    assert message.source == WheelFeedback.SOURCE_UNITY
    assert [m.steer_position for m in message.modules] == pytest.approx([0.4] * 4)
    assert [m.drive_velocity for m in message.modules] == pytest.approx([3.0] * 4)
    assert list(mirror.name) == list(JOINTS)
    assert list(mirror.position[:4]) == pytest.approx([0.4] * 4)


@pytest.mark.parametrize("model", ["old", "v82"])
def test_a_unity_that_starts_late_still_learns_which_rover_to_show(ros, model):
    with rig(ros, rover_model=model) as (_node, probe, _joints, _effort):
        probe.listen("unity/rover_model", String, LATCHED)  # subscribed after the announcement
        wait_for(lambda: probe.count("unity/rover_model"), 10, "rover model")
        assert [m.data for m in probe.messages("unity/rover_model")] == [model]


def test_efforts_go_to_unity_steering_first_each_in_the_order_of_the_wheels(ros):
    values = [0.1, 0.2, 0.3, 0.4, -0.1, -0.2, -0.3, -0.4]
    with rig(ros) as (_node, probe, joints, effort):
        keep_sending(probe, joints, effort, values)
        wait_for(lambda: any(probe.data(EFFORT)[-1]) if probe.count(EFFORT) else False, 10, "u")
        sent = probe.data(EFFORT)[-1]
    assert sent == pytest.approx(values)


def test_the_command_order_sets_the_order_of_the_wheels(ros):
    values = [0.1, 0.2, 0.3, 0.4, -0.1, -0.2, -0.3, -0.4]
    with rig(ros, command_order=["br", "bl", "fr", "fl"]) as (_node, probe, joints, effort):
        keep_sending(probe, joints, effort, values)
        wait_for(lambda: probe.count(EFFORT) and any(probe.data(EFFORT)[-1]), 10, "u")
        sent = probe.data(EFFORT)[-1]
    assert sent == pytest.approx([0.4, 0.3, 0.2, 0.1, -0.4, -0.3, -0.2, -0.1])


def test_deadband_and_max_duty_rescale_the_effort(ros):
    with rig(ros, deadband=0.1, max_duty=0.5) as (_node, probe, joints, effort):
        keep_sending(probe, joints, effort, [1.0] * 8)
        wait_for(lambda: probe.count(EFFORT) and any(probe.data(EFFORT)[-1]), 10, "u")
        sent = probe.data(EFFORT)[-1]
    assert sent == pytest.approx([0.5] * 8)


def test_nothing_is_sent_when_unity_runs_the_loops(ros):
    with rig(ros, publish_effort=False) as (_node, probe, joints, effort):
        keep_sending(probe, joints, effort, [0.5] * 8)
        wait_for(lambda: probe.count("mobility/wheel_feedback") > 20, 10, "feedback")
        assert probe.count(EFFORT) == 0


def test_the_effort_goes_to_zero_when_the_controller_goes_quiet(ros):
    with rig(ros, effort_timeout=0.2) as (_node, probe, joints, effort):
        timer = keep_sending(probe, joints, effort, [0.5] * 8)
        wait_for(lambda: probe.count(EFFORT) and any(probe.data(EFFORT)[-1]), 10, "u")
        probe.destroy_timer(timer)
        keep_sending(probe, joints, effort, values=None)
        wait_for(lambda: probe.data(EFFORT)[-1] == [0.0] * 8, 5, "zero effort")


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_an_effort_that_is_not_finite_gives_no_effort(ros, bad):
    with rig(ros) as (_node, probe, joints, effort):
        keep_sending(probe, joints, effort, [bad] * 8)
        wait_for(lambda: probe.count(EFFORT) > 20, 10, "commands")
        rows = probe.data(EFFORT)
    assert all(v == 0.0 for row in rows for v in row)


def test_a_joint_unity_stopped_sending_is_dropped(ros):
    with rig(ros, source_timeout=0.2) as (_node, probe, joints, effort):
        timer = keep_sending(probe, joints, effort)
        wait_for(lambda: probe.count("mobility/wheel_feedback") > 3, 10, "feedback")
        probe.destroy_timer(timer)
        settle(0.5)  # longer than the timeout, the last joints have gone quiet
        count = probe.count("mobility/wheel_feedback")
        settle(0.5)
        assert probe.count("mobility/wheel_feedback") == count


def test_a_value_that_is_not_finite_is_not_fresh(ros):
    with rig(ros) as (_node, probe, joints, effort):
        keep_sending(probe, joints, effort, angle=math.nan, speed=math.nan)
        wait_for(lambda: probe.count("mobility/wheel_feedback") > 5, 10, "feedback")
        messages = probe.messages("mobility/wheel_feedback")
    assert all(WheelFeedbackMsg.to_dicts(m)[2] == [] for m in messages)


@pytest.mark.parametrize(
    "name,value",
    [("update_rate", 0.0), ("command_order", ["fl", "fl", "bl", "br"]), ("max_duty", 1.5)],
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
