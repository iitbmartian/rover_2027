"""Start the drive stack on the mock adapter: the same nodes as on the rover, no simulator.

ros2 launch rover_fakes mock.launch.py input:=keyboard

The arguments are those of rover_bringup mobility.launch.py, which builds the stack; the mock is
its one target here, with config/mock_drive.yaml. Wheel odometry runs and publishes tf, since no
state estimator does.
"""

import importlib.util
import os
from functools import partial

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction


class MockStack:
    """The mobility launch with the mock as its target.

    MockStack().description()
    """

    def __init__(self):
        share = get_package_share_directory("rover_bringup")
        path = os.path.join(share, "launch", "mobility.launch.py")
        spec = importlib.util.spec_from_file_location("mobility_launch", path)
        self.mobility = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mobility)
        self.targets = {
            "mock": self.mobility.Target(
                "rover_fakes",
                "mock_adapter",
                "mock_adapter",
                "mock_drive.yaml",
                False,
                odometry=True,
                launch_file="fakes.launch.py",
                launch_arguments=(("node", "mock_adapter"),),
            )
        }

    def description(self):
        arguments = self.mobility.declared_arguments(self.targets, default="mock")
        setup = partial(self.mobility.setup, targets=self.targets)
        return LaunchDescription([*arguments, OpaqueFunction(function=setup)])


def generate_launch_description():
    return MockStack().description()
