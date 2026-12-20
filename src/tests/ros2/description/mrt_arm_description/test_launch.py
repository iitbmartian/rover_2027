"""arm_description.launch.py: the transforms of the arm, all with the prefix arm/, from the two
measured joints alone."""

import pytest
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_test_utils import NodeProcess, Probe, wait_for
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

pytestmark = pytest.mark.rostest

LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MEASURED = JointState(name=["shoulder_pitch_joint", "elbow_pitch_joint"], position=[0.3, -0.5])


@pytest.mark.limit(60)
def test_the_model_moves_with_the_measured_joints_and_its_frames_have_the_prefix(ros):
    launch = NodeProcess(["ros2", "launch", "mrt_arm_description", "arm_description.launch.py"])
    probe = Probe("arm_description_probe")
    probe.listen("tf", TFMessage, 100)
    probe.listen("tf_static", TFMessage, LATCHED)
    probe.every(0.05, lambda: MEASURED, JointState, "arm/joint_states")

    def turns():
        """{child frame: the x of its rotation}. Both joints turn about x."""
        messages = [*probe.messages("tf_static"), *probe.messages("tf", 50)]
        return {t.child_frame_id: t.transform.rotation.x for m in messages for t in m.transforms}

    try:
        with ros.running(probe):
            wait_for(lambda: abs(turns().get("arm/upper_arm_link", 0.0)) > 0.1, 30, "the shoulder")
            wait_for(lambda: "arm/tool_link" in turns(), 5, "the fixed frames")
            assert all(frame.startswith("arm/") for frame in turns())
    finally:
        launch.stop()
