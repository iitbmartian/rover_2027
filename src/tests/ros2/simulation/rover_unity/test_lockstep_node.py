"""In lockstep the adapter makes /clock from Unity's stamps and answers each state."""

import pytest
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from rover_drive_adapter.joints.joint_names import JOINTS
from rover_test_utils import Probe, wait_for
from rover_unity.drive.unity_drive_node import UnityDriveNode
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

pytestmark = pytest.mark.ros


def test_a_state_of_unity_moves_the_clock_and_is_answered(ros):
    node = UnityDriveNode(parameter_overrides=[Parameter("lockstep", value=True)])
    probe = Probe("unity_side")
    probe.listen("clock", Clock)
    probe.listen("unity/step_cmd", Float64MultiArray)
    joints = probe.create_publisher(JointState, "unity/joint_states", 10)
    with ros.running(node, probe):
        wait_for(lambda: joints.get_subscription_count(), 10, "the adapter")
        state = JointState(name=list(JOINTS), position=[0.0] * 8, velocity=[0.0] * 8)
        state.header.stamp.sec = 5

        def answered():
            joints.publish(state)
            return probe.count("clock") and probe.count("unity/step_cmd")

        wait_for(answered, 10, "the answer")
        clock = probe.messages("clock")[-1].clock
        reply = probe.data("unity/step_cmd")[-1]
    assert clock.sec == 5
    assert reply[0] == 5.0 and reply[2:] == [0.0] * 8


def test_lockstep_without_ros_wheel_loops_is_refused(ros):
    overrides = [Parameter("lockstep", value=True), Parameter("publish_effort", value=False)]
    with pytest.raises(ValueError, match="publish_effort"):
        UnityDriveNode(parameter_overrides=overrides)
