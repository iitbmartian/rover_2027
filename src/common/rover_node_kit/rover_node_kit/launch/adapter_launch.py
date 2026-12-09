"""The launch description of one drive adapter node, for the launch file of the package it is in."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

from rover_node_kit.launch.node_settings import NodeSettings


class AdapterLaunch:
    """A drive adapter: its executable, name and settings file, after the shared rover limits.

    Args:
        package: the package of the adapter.
        executable: its executable.
        name: its node name.
        settings: its settings file, relative to the package's config/.

    Example:
        AdapterLaunch("rover_gazebo", "gazebo_adapter.py", "gazebo_adapter", "drive/adapter.yaml")
    """

    def __init__(self, package, executable, name, settings):
        self._package = package
        self._executable = executable
        self._name = name
        self._settings = settings

    def description(self):
        """The four NodeSettings arguments, then the node."""
        return LaunchDescription([*NodeSettings.arguments(), OpaqueFunction(function=self.nodes)])

    def nodes(self, context):
        """The adapter's Node action, for the settings in `context`."""
        settings = NodeSettings.read(context)
        limits = Path(get_package_share_directory("rover_description")) / "config"
        own = Path(get_package_share_directory(self._package)) / "config" / self._settings
        return [
            Node(
                package=self._package,
                executable=self._executable,
                name=self._name,
                output="screen",
                parameters=settings.parameters([str(limits / "rover_limits.yaml"), str(own)]),
                remappings=list(settings.renames),
            )
        ]
