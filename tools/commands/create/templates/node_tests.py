"""The ROS tests of a new node: start, contract and launch file."""

from .base import write


class NodeTests:
    def __init__(self, spec, node_class):
        self._spec = spec
        self._class = node_class

    def write(self):
        name, cls, suite = self._spec.name, self._class, self._spec.ros2
        write(
            suite / "test_node.py",
            f"""
import pytest

from {name}.node import {cls}

pytestmark = pytest.mark.ros


def test_the_node_starts_with_its_default_parameters(ros):
    node = {cls}()
    try:
        assert node.get_parameter("gain").value == 1.0
    finally:
        node.destroy_node()
""",
        )
        write(
            suite / "test_contract.py",
            f"""
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

from {name}.node import {cls}
from rover_test_utils import Probe, contract_problems, load_contract

CONTRACT = load_contract(Path(get_package_share_directory("{name}")) / "contract.yaml")
pytestmark = pytest.mark.ros


def test_the_node_matches_its_contract(ros):
    watcher, node = Probe("contract_watcher"), {cls}()
    with ros.running(watcher, node):
        assert contract_problems(watcher, CONTRACT, [node.get_name()], timeout=5) == []
""",
        )
        write(
            suite / "test_launch.py",
            f"""
# Starts the node from its launch file, then stops it and checks that it left cleanly.
import unittest
from pathlib import Path

import launch
import launch.actions
import launch.launch_description_sources
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from ament_index_python.packages import get_package_share_directory

from rover_test_utils import isolate_domain

isolate_domain()


@pytest.mark.rostest
def generate_test_description():
    path = Path(get_package_share_directory("{name}")) / "launch" / "{name}.launch.py"
    source = launch.launch_description_sources.PythonLaunchDescriptionSource(str(path))
    included = launch.actions.IncludeLaunchDescription(source)
    return launch.LaunchDescription([included, launch_testing.actions.ReadyToTest()])


class TestStarts(unittest.TestCase):
    def test_the_node_reports_that_it_started(self, proc_output):
        proc_output.assertWaitFor("started", timeout=20)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_every_process_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
""",
        )
