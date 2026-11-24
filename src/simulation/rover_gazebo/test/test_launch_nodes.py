"""Start the simulator nodes as real processes with the shipped config, then drive them.

Checks that every node comes up, that a command reaches the wheels, and that every process
exits cleanly when the launch is stopped. Fake neighbours (clock, controller manager) run in
this test process, so no simulator is needed.
"""

import threading
import unittest
from pathlib import Path

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rover_test_utils import FakeControllerManager, Probe, isolate_domain, wait_for
from rover_test_utils.clock import ClockPublisher
from std_msgs.msg import Float64MultiArray

isolate_domain()

NODES = ["rover_kinematics_node.py", "rocker_coupling_node.py", "control_node.py"]
NODE_NAMES = {"rover_kinematics", "rocker_coupling", "explicit_pid_control"}


@pytest.mark.rostest
def generate_test_description():
    config = Path(get_package_share_directory("rover_gazebo")) / "config" / "rover_control.yaml"
    nodes = [
        launch_ros.actions.Node(
            package="rover_gazebo", executable=exe, parameters=[str(config)], output="screen"
        )
        for exe in NODES
    ]
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()])


class TestRoverNodes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # a context of its own, so this test does not depend on what ran earlier in the process
        cls.context = Context()
        rclpy.init(context=cls.context)
        sim_time = [Parameter("use_sim_time", Parameter.Type.BOOL, True)]
        cls.probe = Probe("launch_probe", context=cls.context, parameter_overrides=sim_time)
        cls.nodes = [
            cls.probe,
            FakeControllerManager(context=cls.context),
            ClockPublisher(rate_hz=100, context=cls.context),
        ]
        cls.executor = SingleThreadedExecutor(context=cls.context)
        for n in cls.nodes:
            cls.executor.add_node(n)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.thread.join(timeout=5)
        for n in cls.nodes:
            n.destroy_node()
        rclpy.shutdown(context=cls.context)

    def test_every_node_comes_up(self):
        wait_for(
            lambda: NODE_NAMES <= set(self.probe.get_node_names()),
            30,
            f"nodes {sorted(NODE_NAMES)}",
        )

    def test_a_command_reaches_the_wheels(self):
        self.probe.listen("wheel_controller/commands", Float64MultiArray)
        pub = self.probe.create_publisher(TwistStamped, "cmd_vel", 10)

        def drive():
            msg = TwistStamped()
            msg.header.stamp = self.probe.get_clock().now().to_msg()
            msg.twist.linear.x = 0.5
            pub.publish(msg)
            rows = self.probe.data("wheel_controller/commands", last=5)
            return any(abs(v) > 1.0 for row in rows for v in row)

        wait_for(drive, 30, "wheel speeds above 1 rad/s after a 0.5 m/s command")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
