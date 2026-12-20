"""The real rover's drive stack on the bench, with simulated wheel boards and no CAN bus.

ros2 launch rover_fakes bench.launch.py input:=keyboard

The arguments are those of rover_bringup mobility.launch.py, which builds the stack with
domain:=real (wheel_joints and the drive nodes). The real board nodes fr_board ... bl_board of
rover_can_boards run beside it, and fake_wheels stands in for the CAN driver and the four boards
on can/<w>/rx and tx.
"""

import importlib.util
import os
from functools import partial

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction


class BenchStack:
    """The mobility launch for the real rover, the wheel board nodes and the fake wheel boards.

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
        nodes = self.mobility.include(
            "rover_can_boards", "boards.launch.py", boards="fr,fl,br,bl", respawn="false"
        )
        fakes = self.mobility.include("rover_fakes", "fakes.launch.py", node="fake_wheels")
        return LaunchDescription([*arguments, OpaqueFunction(function=setup), nodes, fakes])


def generate_launch_description():
    return BenchStack().description()
