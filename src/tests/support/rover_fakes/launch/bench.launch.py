"""The real rover's drive stack on the bench, with simulated wheel boards and no CAN bus.

ros2 launch rover_fakes bench.launch.py input:=keyboard

The arguments are those of rover_bringup mobility.launch.py, which builds the stack with
domain:=real; fake_wheels stands in for the boards, the CAN driver and the board nodes.
"""

import importlib.util
import os
from functools import partial

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


class BenchStack:
    """The mobility launch for the real rover, plus the fake wheel boards.

    BenchStack().description()
    """

    def __init__(self):
        share = get_package_share_directory("rover_bringup")
        path = os.path.join(share, "launch", "mobility.launch.py")
        spec = importlib.util.spec_from_file_location("mobility_launch", path)
        self.mobility = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mobility)
        self.targets = {"real": self.mobility.DOMAINS["real"]}

    def description(self):
        arguments = self.mobility.declared_arguments(self.targets, default="real")
        setup = partial(self.mobility.setup, targets=self.targets)
        names = os.path.join(get_package_share_directory("rover_can"), "config", "can_topics.yaml")
        boards = Node(
            package="rover_fakes",
            executable="fake_wheels",
            name="fake_wheels",
            output="screen",
            parameters=[names],
        )
        return LaunchDescription([*arguments, OpaqueFunction(function=setup), boards])


def generate_launch_description():
    return BenchStack().description()
