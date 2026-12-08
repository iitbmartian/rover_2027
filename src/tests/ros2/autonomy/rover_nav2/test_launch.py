"""navigation.launch.py with sim:=true brings its nodes up, on the simulated clock."""

import time
import unittest

import launch_testing
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from nav2_transforms import send_transforms
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor
from rover_test_utils import Probe
from rover_test_utils.clock import ClockPublisher
from std_srvs.srv import Trigger

pytestmark = pytest.mark.rostest

NODES = [
    "controller_server",
    "smoother_server",
    "planner_server",
    "route_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "bt_navigator",
    "waypoint_follower",
]


@pytest.mark.rostest
@pytest.mark.launch_test
def generate_test_description():
    path = get_package_share_directory("rover_nav2") + "/launch/navigation.launch.py"
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments={"sim": "true"}.items()
    )
    return LaunchDescription([navigation, ReadyToTest()])


class TestNodesComeUp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        cls.probe = Probe("launch_probe", context=cls.context)
        cls.clock = ClockPublisher(context=cls.context, start=10.0)
        cls.executor = SingleThreadedExecutor(context=cls.context)
        cls.executor.add_node(cls.probe)
        cls.executor.add_node(cls.clock)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.probe.destroy_node()
        cls.clock.destroy_node()
        rclpy.shutdown(context=cls.context)

    def call(self, srv_type, name, request, timeout=30.0):
        """The answer, or None if there was none within timeout."""
        client = self.probe.create_client(srv_type, name)
        deadline = time.monotonic() + timeout
        while not client.service_is_ready():
            self.assertLess(time.monotonic(), deadline, f"no service {name}")
            self.executor.spin_once(timeout_sec=0.05)
        future = client.call_async(request)
        self.executor.spin_until_future_complete(future, timeout_sec=timeout)
        self.probe.destroy_client(client)
        return future.result() if future.done() else None

    def test_the_nodes_become_active(self):
        send_transforms(self.probe, "base_footprint")
        deadline = time.monotonic() + 60.0
        manager = "/lifecycle_manager_navigation/is_active"
        # A request sent while the manager is starting the nodes may never be answered: ask again.
        while not getattr(self.call(Trigger, manager, Trigger.Request(), 2.0), "success", False):
            self.assertLess(time.monotonic(), deadline, "Nav2 did not become active")
            self.executor.spin_once(timeout_sec=0.2)
        running = set(self.probe.get_node_names())
        self.assertEqual(set(NODES) - running, set())
        self.assertIn("local_costmap", running)
        self.assertIn("global_costmap", running)
        for node in NODES:
            request = GetParameters.Request(names=["use_sim_time"])
            answer = self.call(GetParameters, f"/{node}/get_parameters", request)
            self.assertTrue(answer and answer.values[0].bool_value, node)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_no_server_crashed(self, proc_info):
        for info in proc_info:
            self.assertNotEqual(info.returncode, -11, info.process_name)
