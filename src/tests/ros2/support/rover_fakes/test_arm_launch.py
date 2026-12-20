"""arm.launch.py of rover_fakes: the arm stands at its zero pose and takes a run, with no
hardware."""

import pytest
from rclpy.action import ActionClient
from rover_msgs.action import ArmJointRun
from rover_test_utils import NodeProcess, Probe, wait_for
from sensor_msgs.msg import JointState

pytestmark = pytest.mark.rostest


@pytest.mark.limit(90)
def test_the_arm_stands_at_its_zero_pose_and_turns_a_joint(ros):
    launch = NodeProcess(["ros2", "launch", "rover_fakes", "arm.launch.py"])
    probe = Probe("arm_launch_probe")
    probe.listen("arm/joint_states", JointState)
    runs = ActionClient(probe, ArmJointRun, "arm/run_joint")

    def angles():
        states = probe.messages("arm/joint_states")
        return dict(zip(states[-1].name, states[-1].position, strict=True)) if states else {}

    try:
        with ros.running(probe):
            wait_for(lambda: len(angles()) == 2, 40, "both joint states")
            assert angles()["elbow_pitch_joint"] == pytest.approx(-1.7657, abs=1e-3)
            wait_for(runs.server_is_ready, 10, "arm/run_joint")
            goal = ArmJointRun.Goal(joint="shoulder", speed=0.2, seconds=2.0)

            def ran():
                sent = runs.send_goal_async(goal)
                wait_for(sent.done, 5, "the answer")
                done = sent.result().get_result_async()
                wait_for(done.done, 10, "the result")
                return done.result().result.success

            wait_for(ran, 20, "a run")  # refused until the mode has arrived
            wait_for(lambda: angles()["shoulder_pitch_joint"] > 0.25, 3, "the turn")
    finally:
        launch.stop()
