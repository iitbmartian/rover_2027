# The brake node is started again when it dies, and the new one starts released.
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
from std_srvs.srv import SetBool

isolate_domain()


@pytest.mark.rostest
def generate_test_description():
    path = get_package_share_directory("rover_fakes") + "/launch/mock.launch.py"
    stack = launch.actions.IncludeLaunchDescription(PythonLaunchDescriptionSource(path))
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()])


def brake_pids():
    """The brake nodes of this test, told apart from others by the ROS domain."""
    domain = f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '')}".encode()
    found = set()
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            words = (proc / "cmdline").read_bytes().split(b"\0")
            if any(w.endswith(b"lib/rover_safety/brake") for w in words):
                if domain in (proc / "environ").read_bytes().split(b"\0"):
                    found.add(int(proc.name))
        except OSError:
            continue
    return found


class TestBrakeRespawn(unittest.TestCase):
    def test_a_killed_brake_node_comes_back_released(self):
        context = rclpy.context.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("respawn_check", context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        states = []
        node.create_subscription(Bool, "safety/brake", lambda m: states.append(m.data), 10)
        ask = node.create_client(SetBool, "safety/brake_request")

        def until(condition, what, timeout=20.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.1)
                if condition():
                    return
            self.fail(what)

        until(lambda: states and brake_pids(), "no brake node")
        self.assertFalse(states[-1], "the stack must start released")

        def stopped():
            if ask.service_is_ready() and not states[-1]:
                ask.call_async(SetBool.Request(data=True))
                end = time.monotonic() + 1.0
                while time.monotonic() < end:
                    executor.spin_once(timeout_sec=0.1)
            return states[-1]

        until(stopped, "the stop")
        old = brake_pids()
        for pid in old:
            os.kill(pid, signal.SIGKILL)
        until(lambda: brake_pids() - old, "the brake node was not started again")
        states.clear()
        until(lambda: states, "the new node does not publish")
        self.assertFalse(states[-1], "the new node must start released, a stop does not survive it")
        until(stopped, "the new node does not take a stop")
        node.destroy_node()
        rclpy.shutdown(context=context)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_the_processes_exit_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, [0, -signal.SIGKILL])
