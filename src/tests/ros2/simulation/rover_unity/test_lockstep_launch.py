# lockstep:=true link:=rover: a fake Unity that steps only when answered, the real controller.
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rosgraph_msgs.msg import Clock
from rover_drive_joints.joint_names import JOINTS
from rover_test_utils import isolate_domain
from rover_test_utils.brake import BrakeRelease
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

isolate_domain()


@pytest.mark.rostest
def generate_test_description():
    # joints.launch.py domain:=unity and mobility.launch.py with unity_lockstep.yaml
    path = get_package_share_directory("rover_fakes") + "/launch/unity.launch.py"
    stack = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={
            "unity_control": "effort",
            "lockstep": "true",
            "link": "rover",
        }.items(),
    )
    path = get_package_share_directory("rover_teleop") + "/launch/teleop.launch.py"
    brake = launch.actions.GroupAction(
        [
            launch.actions.IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path), launch_arguments={"input": "none"}.items()
            )
        ],
        forwarding=False,
    )
    return launch.LaunchDescription([brake, stack, launch_testing.actions.ReadyToTest()])


class TestLockstep(unittest.TestCase):
    def test_unity_steps_through_and_the_controller_drives(self):
        context = rclpy.context.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("fake_unity", context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        states = node.create_publisher(JointState, "unity/joint_states", 10)
        drive = node.create_publisher(TwistStamped, "cmd_vel", 10)
        sim = {"t": 1.0, "angle": 0.0, "steps": 0, "effort": 0.0, "clock": 0.0}

        def publish():
            msg = JointState(name=list(JOINTS))
            msg.header.stamp.sec = int(sim["t"])
            msg.header.stamp.nanosec = int(round((sim["t"] % 1.0) * 1e9)) % 1_000_000_000
            msg.position = [0.0] * 4 + [sim["angle"]] * 4
            msg.velocity = [0.0] * 8
            states.publish(msg)

        def step(msg):
            if abs(msg.data[0] - sim["t"]) > 1e-6:
                return
            sim["t"] = round(sim["t"] + msg.data[1], 9)
            sim["steps"] += 1
            sim["effort"] = max(sim["effort"], max(abs(u) for u in msg.data[6:]))
            publish()

        node.create_subscription(Float64MultiArray, "unity/step_cmd", step, 10)
        node.create_subscription(
            Clock, "/clock", lambda m: sim.update(clock=m.clock.sec + m.clock.nanosec * 1e-9), 10
        )

        release = BrakeRelease(node)

        def command():
            if not release.step():
                return
            twist = TwistStamped()
            twist.twist.linear.x = 0.5
            drive.publish(twist)

        node.create_timer(0.05, command)
        node.create_timer(0.5, publish)  # until Unity is first answered, and after a lost answer
        end = time.monotonic() + 60.0
        while time.monotonic() < end and not (sim["t"] > 4.0 and sim["effort"] > 0.05):
            executor.spin_once(timeout_sec=0.01)
        node.destroy_node()
        rclpy.shutdown(context=context)
        self.assertGreater(sim["t"], 4.0, sim)
        self.assertGreater(sim["effort"], 0.05, sim)
        self.assertAlmostEqual(sim["clock"], sim["t"], delta=0.05)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, [0, -2])
