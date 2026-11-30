# The mock drive stack from its launch file passes the acceptance drive, then stops cleanly.
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rover_test_utils import isolate_domain

isolate_domain()


@pytest.mark.rostest
def generate_test_description():
    path = get_package_share_directory("rover_bringup") + "/launch/mobility.launch.py"
    stack = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={"domain": "mock", "publish_odom": "true"}.items(),
    )
    drive = launch_ros.actions.Node(
        package="rover_tests", executable="scripted_drive.py", output="screen"
    )
    description = launch.LaunchDescription([stack, drive, launch_testing.actions.ReadyToTest()])
    return description, {"drive": drive}


class TestAcceptanceDrive(unittest.TestCase):
    def test_every_segment_passes(self, proc_info, drive):
        # the drive exits with 1 if any segment fails
        proc_info.assertWaitForShutdown(process=drive, timeout=120)
        launch_testing.asserts.assertExitCodes(proc_info, process=drive)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
