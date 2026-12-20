# The stack from its launch file with a fake Unity as a process: the settings file loads, the
# wheel controller gives Unity its gains and enables the loops, and everything stops cleanly.
import sys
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
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import isolate_domain
from std_msgs.msg import Bool, String

isolate_domain()

FAKE = Path(__file__).resolve().parents[3] / "support" / "fakes" / "fake_unity.py"


@pytest.mark.rostest
def generate_test_description():
    # the joints of Unity and the controls with unity.yaml, as a person starts them
    path = get_package_share_directory("rover_fakes") + "/launch/unity.launch.py"
    stack = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={"unity_control": "setpoint"}.items(),
    )
    # the brake, as a person starts it before the drive; the one brake node of the stack
    teleop = get_package_share_directory("rover_teleop") + "/launch/teleop.launch.py"
    brake = launch.actions.GroupAction(
        [
            launch.actions.IncludeLaunchDescription(
                PythonLaunchDescriptionSource(teleop), launch_arguments={"input": "none"}.items()
            )
        ],
        forwarding=False,
    )
    unity = launch.actions.ExecuteProcess(cmd=[sys.executable, str(FAKE)], output="screen")
    parts = [brake, stack, unity, launch_testing.actions.ReadyToTest()]
    return launch.LaunchDescription(parts), {"unity": unity}


class TestSetpointStack(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # its own context: another test of the same process may already have started the default one
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        cls.node = rclpy.create_node("launch_check", context=cls.context)
        cls.executor = rclpy.executors.SingleThreadedExecutor(context=cls.context)
        cls.executor.add_node(cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown(context=cls.context)

    def wait_for(self, msg_type, topic, accept, qos=10, timeout=30.0):
        seen = []
        sub = self.node.create_subscription(msg_type, topic, seen.append, qos)
        end = time.monotonic() + timeout
        while time.monotonic() < end and not any(accept(m) for m in seen):
            self.executor.spin_once(timeout_sec=0.1)
        self.node.destroy_subscription(sub)
        return any(accept(m) for m in seen)

    def test_unity_gets_the_gains_and_the_loops_are_enabled(self):
        self.assertTrue(
            self.wait_for(String, "mobility/controller_config", lambda m: bool(m.data), LATCHED)
        )
        self.assertTrue(self.wait_for(Bool, "mobility/controller_enable", lambda m: m.data))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
