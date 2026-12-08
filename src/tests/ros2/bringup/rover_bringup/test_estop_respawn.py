# The estop node is started again when it dies, and the new one starts stopped.
import os
import signal
import time
import unittest
from pathlib import Path

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rover_test_utils import isolate_domain
from std_msgs.msg import Bool

isolate_domain()


@pytest.mark.rostest
def generate_test_description():
    path = get_package_share_directory("rover_bringup") + "/launch/mobility.launch.py"
    stack = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments={"domain": "mock"}.items()
    )
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


def estop_pids():
    """The estop nodes of this test, told apart from others by the ROS domain."""
    domain = f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '')}".encode()
    found = set()
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            words = (proc / "cmdline").read_bytes().split(b"\0")
            if any(w.endswith(b"lib/rover_drive_control/estop") for w in words):
                if domain in (proc / "environ").read_bytes().split(b"\0"):
                    found.add(int(proc.name))
        except OSError:
            continue
    return found


class TestEstopRespawn(unittest.TestCase):
    def test_a_killed_estop_node_comes_back_and_stops(self):
        context = rclpy.context.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("respawn_check", context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        states = []
        node.create_subscription(Bool, "mobility/estop", lambda m: states.append(m.data), 10)
        ask = node.create_publisher(Bool, "mobility/estop_request", 10)

        def until(condition, what, timeout=20.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.1)
                if condition():
                    return
            self.fail(what)

        until(lambda: states and estop_pids(), "no estop node")
        self.assertTrue(states[-1], "the stack must start stopped")

        def released():
            if ask.get_subscription_count() and states[-1]:
                ask.publish(Bool(data=False))
                end = time.monotonic() + 1.0  # longer than the hold-off
                while time.monotonic() < end:
                    executor.spin_once(timeout_sec=0.1)
            return not states[-1]

        until(released, "the release")
        old = estop_pids()
        for pid in old:
            os.kill(pid, signal.SIGKILL)
        until(lambda: estop_pids() - old, "the estop node was not started again")
        states.clear()
        until(lambda: states, "the new node does not publish")
        self.assertTrue(states[-1], "the new node must start stopped")
        until(released, "the new node does not take a release")
        node.destroy_node()
        rclpy.shutdown(context=context)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_the_processes_exit_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, [0, -signal.SIGKILL])
