"""The controls and the teleop together, for the launch files of the test stands.

On the rover each has a launch file of its own. A test stand is one launch, so it composes them.
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

INPUTS = ["keyboard", "keyboard_terminal", "joy", "none"]


def share(package, *parts):
    return os.path.join(get_package_share_directory(package), *parts)


class ControlsStack:
    """rover_bringup mobility.launch.py with one parameters file, and rover_teleop teleop.launch.py.

    options: the names the `parameters` argument takes, default the one it has. find(name): the path
    of the parameters file of a name, empty for the files of configs/mobility/parameters.

    Example:
        stack = ControlsStack(("hardware",), "hardware")
        LaunchDescription([*stack.arguments(), OpaqueFunction(function=stack.setup)])
    """

    def __init__(self, options, default, find=None):
        spec = importlib.util.spec_from_file_location(
            "mobility_launch", share("rover_bringup", "launch", "mobility.launch.py")
        )
        self.mobility = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.mobility)
        self.launch = self.mobility.MobilityLaunch(options, default, find)
        self.default = default

    def arguments(self):
        """Those of mobility.launch.py, and who drives."""
        who = DeclareLaunchArgument(
            "input", default_value="none", choices=INPUTS, description="who drives"
        )
        return [*self.launch.arguments(), who]

    def setup(self, context):
        """The brake and the input first, then the controls."""
        return [self.teleop(context), *self.launch.setup(context)]

    @staticmethod
    def include(package, launch_file, **arguments):
        """The launch file of a package, started with these launch arguments."""
        source = PythonLaunchDescriptionSource(share(package, "launch", launch_file))
        given = {name: str(value) for name, value in arguments.items()}
        return IncludeLaunchDescription(source, launch_arguments=given.items())

    def teleop(self, context):
        """The teleop on wall time, with the parameters file and extra_params as the controls."""

        files = [
            self.launch.settings_file(self.value(context, "parameters")),
            self.value(context, "extra_params"),
        ]
        return self.include(
            "rover_teleop",
            "teleop.launch.py",
            input=self.value(context, "input"),
            params=",".join(path for path in files if path),
            names=self.value(context, "names"),
            use_sim_time="false",
        )

    @staticmethod
    def value(context, name):
        """The value of a launch argument."""
        return LaunchConfiguration(name).perform(context)
