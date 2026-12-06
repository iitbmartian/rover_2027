# Starts each side from the launch file, then stops it and checks that it left cleanly.
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rover_test_utils import isolate_domain

isolate_domain()


@pytest.mark.rostest
def generate_test_description():
    from ament_index_python.packages import get_package_share_directory  # noqa: PLC0415

    path = get_package_share_directory("rover_comms") + "/launch/comms.launch.py"
    both = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path), launch_arguments={"side": side}.items()
        )
        for side in ("base", "rover")
    ]
    return launch.LaunchDescription([*both, launch_testing.actions.ReadyToTest()])


class TestStarts(unittest.TestCase):
    def test_the_nodes_report_that_they_started(self, proc_output):
        proc_output.assertWaitFor("started", timeout=20)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
