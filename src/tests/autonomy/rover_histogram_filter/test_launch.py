"""histogram_filter.launch.py with the IMU, GPS and noise arguments written as True and 1."""

import time
import unittest
from pathlib import Path

import launch_testing
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor
from rover_msgs.msg import WheelNoiseMode
from rover_test_utils import Probe, contract_problems, load_contract
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

SHARE = Path(get_package_share_directory("rover_histogram_filter"))
BASE = Path(get_package_share_directory("rover_localization_base"))
WHEELS = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
JOINTS = [f"{w}_{k}" for w in ("fl", "fr", "bl", "br") for k in ("drive", "steer")]
NODES = [
    "histogram_filter_node",
    "navsat_transform_node",
    "gps_relay",
    "covariance_relay",
    "steer_wheel_splitter",
    "wheel_body_velocity",
    *WHEELS,
]


# the layer marker has to be here: a module level pytestmark is not seen on a launch test
@pytest.mark.launch_test
@pytest.mark.rostest
def generate_test_description():
    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(SHARE / "launch" / "histogram_filter.launch.py")),
        launch_arguments={
            "use_imu": "True",
            "use_gps": "1",
            "noisy_wheels": "True",
            "use_sim_time": "false",
        }.items(),
    )
    return LaunchDescription([ekf, ReadyToTest()])


class TestEstimation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        cls.probe = Probe("launch_probe", context=cls.context)
        cls.probe.listen("odometry/filtered", Odometry)
        cls.probe.listen("tf", TFMessage)
        cls.joints = cls.probe.create_publisher(JointState, "mobility/joint_states", 10)
        cls.modes = [
            cls.probe.create_publisher(WheelNoiseMode, f"{w}/noise_mode", 10) for w in WHEELS
        ]
        cls.executor = SingleThreadedExecutor(context=cls.context)
        cls.executor.add_node(cls.probe)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.probe.destroy_node()
        rclpy.shutdown(context=cls.context)

    def spin_until(self, condition, what, timeout=40.0, each=lambda: None):
        deadline = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), deadline, f"timed out waiting for {what}")
            each()
            self.executor.spin_once(timeout_sec=0.01)

    def parameter(self, node, name):
        client = self.probe.create_client(GetParameters, f"{node}/get_parameters")
        self.spin_until(client.service_is_ready, f"{node} parameters")
        future = client.call_async(GetParameters.Request(names=[name]))
        self.spin_until(future.done, f"{node} {name}")
        self.probe.destroy_client(client)
        return future.result().values[0]

    def test_1_the_graph_matches_the_contract(self):
        self.spin_until(lambda: set(NODES) <= set(self.probe.get_node_names()), "the nodes")
        contract = load_contract(SHARE / "contract.yaml")
        base = load_contract(BASE / "contract.yaml")
        for side in ("publishes", "subscribes"):
            kept = [e for e in contract[side] if "publish_grid" not in e.get("note", "")]
            contract[side] = kept + base[side]
        self.assertEqual(contract_problems(self.probe, contract, NODES, timeout=20), [])

    def test_2_true_and_1_turn_the_options_on(self):
        self.assertTrue(self.parameter("histogram_filter_node", "use_imu").bool_value)
        self.assertTrue(self.parameter("histogram_filter_node", "use_gps").bool_value)
        self.assertTrue(self.parameter("histogram_filter_node", "publish_tf").bool_value)
        self.assertFalse(self.parameter("histogram_filter_node", "use_sim_time").bool_value)
        for wheel in WHEELS:
            self.assertEqual(self.parameter(wheel, "noise_stddev").double_value, 3.3367)
            self.assertEqual(self.parameter(wheel, "wheel_radius").double_value, 0.14985)

    def test_3_wheel_data_reaches_the_filter(self):
        def drive():
            # noise mode with no spread makes every wheel read exactly 0.5 m/s straight ahead
            for pub in self.modes:
                pub.publish(WheelNoiseMode(noisy_mode=True, mean=0.5, stddev=0.0))
            msg = JointState(name=JOINTS, position=[0.0] * 8, velocity=[0.0] * 8)
            msg.header.stamp = self.probe.get_clock().now().to_msg()
            self.joints.publish(msg)
            time.sleep(0.01)

        def at_speed():
            rows = self.probe.messages("odometry/filtered")
            return bool(rows) and abs(rows[-1].twist.twist.linear.x - 0.5) < 0.05

        self.spin_until(at_speed, "0.5 m/s from the filter", each=drive)
        self.spin_until(
            lambda: any(
                t.header.frame_id == "odom" and t.child_frame_id == "base_footprint"
                for m in self.probe.messages("tf")
                for t in m.transforms
            ),
            "odom to base_footprint",
            each=drive,
        )


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_our_nodes_leave_cleanly(self, proc_info):
        ours = ("covariance_relay", "steer_wheel_", "wheel_body_velocity")
        for info in proc_info:
            if info.process_name.startswith(ours):
                self.assertEqual(info.returncode, 0, info.process_name)
