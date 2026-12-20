"""red_zone.launch.py starts the node on the names of config/names.yaml and config/launch.yaml,
and it leaves cleanly."""

import unittest
from pathlib import Path

import launch
import launch.actions
import launch.launch_description_sources
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rover_test_utils import isolate_domain

isolate_domain()

SHARE = Path(get_package_share_directory("rover_perception"))
NAMES = yaml.safe_load((SHARE / "config" / "names.yaml").read_text())["red_zone"]
LAUNCH_VALUES = yaml.safe_load((SHARE / "config" / "launch.yaml").read_text())


# the layer marker has to be here: a module level pytestmark is not seen on a launch test
@pytest.mark.launch_test
@pytest.mark.rostest
def generate_test_description():
    path = SHARE / "launch" / "red_zone.launch.py"
    source = launch.launch_description_sources.PythonLaunchDescriptionSource(str(path))
    included = launch.actions.IncludeLaunchDescription(source)
    return launch.LaunchDescription([included, launch_testing.actions.ReadyToTest()])


class TestStarts(unittest.TestCase):
    def test_the_node_reports_that_it_started(self, proc_output):
        proc_output.assertWaitFor("red zone detector up", timeout=20)

    def test_the_names_of_the_file_are_used(self, proc_output):
        proc_output.assertWaitFor("waiting for a calibrate call", timeout=20)
        assert LAUNCH_VALUES == {"use_sim_time": False}
        context = rclpy.context.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("names_probe", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        try:
            wanted = {"/" + NAMES[p] for p in ("color_image", "depth_image", "camera_info")}
            wanted_out = {"/" + NAMES[p] for p in ("zone_points", "zone_overlay")}
            service = "/" + NAMES["calibrate"]
            deadline = node.get_clock().now().nanoseconds + 20e9
            while node.get_clock().now().nanoseconds < deadline:
                topics = {name for name, _ in node.get_topic_names_and_types()}
                services = {name for name, _ in node.get_service_names_and_types()}
                if wanted | wanted_out <= topics and service in services:
                    break
                executor.spin_once(timeout_sec=0.2)
            assert wanted | wanted_out <= topics, topics
            assert service in services, services
        finally:
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
