# The controls with Unity's joints (rover_fakes unity.launch.py) and ekf.launch.py together: a fake
# Unity IMU and joint states go through the adapter into the filter.
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry
from rover_drive_joints.joint_names import JOINTS
from rover_test_utils import isolate_domain
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage

isolate_domain()


@pytest.mark.rostest
def generate_test_description():
    parts = [
        # the filter owns odom -> base_footprint
        ("rover_fakes", "unity.launch.py", {"publish_tf": "false"}),
        ("rover_ekf", "ekf.launch.py", {"use_imu": "true", "use_sim_time": "false"}),
    ]
    stack = [
        launch.actions.GroupAction(
            [
                launch.actions.IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        f"{get_package_share_directory(package)}/launch/{file}"
                    ),
                    launch_arguments=given.items(),
                )
            ],
            forwarding=False,  # two terminals: neither sees the arguments of the other
        )
        for package, file, given in parts
    ]
    return launch.LaunchDescription([*stack, launch_testing.actions.ReadyToTest()])


class TestUnityEstimation(unittest.TestCase):
    def test_the_filter_runs_on_unity_data(self):
        context = rclpy.context.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("fake_unity_sensors", context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        imu_pub = node.create_publisher(Imu, "unity/imu", 10)
        joint_pub = node.create_publisher(JointState, "unity/joint_states", 10)
        filtered, frames = [], set()
        node.create_subscription(Odometry, "odometry/filtered", filtered.append, 10)
        latched = rclpy.qos.QoSProfile(
            depth=10, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
        )
        node.create_subscription(
            TFMessage,
            "tf_static",
            lambda m: frames.update(t.child_frame_id for t in m.transforms),
            latched,
        )

        def send():
            imu = Imu()
            imu.header.frame_id = "imu_link"
            imu.orientation.w = 1.0
            imu.linear_acceleration.z = 9.81
            imu_pub.publish(imu)
            speed = [0.0] * 4 + [2.0] * 4
            joint_pub.publish(JointState(name=list(JOINTS), position=[0.0] * 8, velocity=speed))

        node.create_timer(0.02, send)
        end = time.monotonic() + 40.0

        def moving():
            return filtered and filtered[-1].twist.twist.linear.x > 0.1 and "imu_link" in frames

        while time.monotonic() < end and not moving():
            executor.spin_once(timeout_sec=0.05)
        node.destroy_node()
        rclpy.shutdown(context=context)
        self.assertIn("imu_link", frames)
        self.assertTrue(filtered, "no odometry/filtered")
        self.assertGreater(filtered[-1].twist.twist.linear.x, 0.1)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, [0, -2])
