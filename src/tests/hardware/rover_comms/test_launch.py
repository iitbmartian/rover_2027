# Starts the rover and the base gateway of config/site.yaml from the launch file, then stops them
# and checks that they left cleanly.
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

    share = get_package_share_directory("rover_comms")
    # the package's own site file, not ROVER_SITE: after an install that names other computers
    site = share + "/config/site.yaml"
    both = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share + "/launch/comms.launch.py"),
            launch_arguments={"host": host, "site": site}.items(),
        )
        for host in ("base1", "rpi")
    ]
    return launch.LaunchDescription([*both, launch_testing.actions.ReadyToTest()])


class TestStarts(unittest.TestCase):
    def test_each_listed_node_reports_that_it_started(self, proc_output):
        for node in (
            "link_echo",
            "link_heartbeat",
            "link_watchdog",
            "bridge_supervisor",
            "link_probe",
        ):
            proc_output.assertWaitFor(f"[{node}]: started", timeout=20)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
