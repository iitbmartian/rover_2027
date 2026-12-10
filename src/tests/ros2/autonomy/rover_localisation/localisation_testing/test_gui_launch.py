"""The launch file brings up the window, and it closes when asked. Needs a display."""

import os
import unittest
from pathlib import Path

import launch
import launch_testing
import launch_testing.actions
import pytest
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

pytestmark = [
    pytest.mark.rostest,
    pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="needs a display"),
]


# the layer marker has to be here: a module level pytestmark is not seen on a launch test
@pytest.mark.launch_test
@pytest.mark.rostest
@pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="needs a display")
def generate_test_description():
    file = Path(get_package_share_directory("localisation_testing"), "launch",
                "localisation_testing.launch.py")  # fmt: skip
    included = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(file)))
    return launch.LaunchDescription([included, launch_testing.actions.ReadyToTest()])


class TestWindow(unittest.TestCase):
    def test_the_window_stays_up(self, proc_info):
        proc_info.assertWaitForStartup(process="localisation_gui.py", timeout=20)
        with self.assertRaises(AssertionError):
            proc_info.assertWaitForShutdown(process="localisation_gui.py", timeout=8)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_it_ended_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
