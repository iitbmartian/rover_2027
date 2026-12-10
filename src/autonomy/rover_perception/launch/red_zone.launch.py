"""The red zone detector, on the camera topics of config/names.yaml.

ros2 launch rover_perception red_zone.launch.py                     # real rover
ros2 launch rover_perception red_zone.launch.py use_sim_time:=true  # Gazebo
ros2 service call /red_zone/calibrate std_srvs/srv/Trigger          # camera on clean soil
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = "rover_perception"


class LaunchSettings:
    """Values of one launch YAML file. An unset one stops the launch."""

    def __init__(self, path):
        self._path = path
        with open(path, encoding="utf-8") as file:
            self._values = yaml.safe_load(file) or {}

    def read(self, name):
        value = self._values.get(name)
        if value is None:
            raise RuntimeError(f"launch value {name} is unset: set it in {self._path}")
        return value


class RedZoneLaunch:
    """The red_zone node with its parameter file and the names behind its placeholders."""

    PLACEHOLDERS = (
        "color_image",
        "depth_image",
        "camera_info",
        "zone_points",
        "zone_overlay",
        "calibrate",
    )

    def __init__(self, share):
        config = os.path.join(share, "config")
        self._params = os.path.join(config, "red_zone.yaml")
        self._settings = LaunchSettings(os.path.join(config, "launch.yaml"))
        self._names = LaunchSettings(os.path.join(config, "names.yaml"))

    def description(self):
        use_sim_time = str(self._settings.read("use_sim_time")).lower()
        return LaunchDescription(
            [
                DeclareLaunchArgument(
                    "use_sim_time", default_value=use_sim_time, description="use /clock"
                ),
                DeclareLaunchArgument(
                    "params_file", default_value=self._params, description="parameter file"
                ),
                self._node(),
            ]
        )

    def _remappings(self):
        names = self._names.read("red_zone")
        unset = [p for p in self.PLACEHOLDERS if not names.get(p)]
        if unset:
            raise RuntimeError(f"names {unset} of red_zone are unset in config/names.yaml")
        return [(p, names[p]) for p in self.PLACEHOLDERS]

    def _node(self):
        use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
        return Node(
            package=PACKAGE,
            executable="red_zone",
            name="red_zone",
            output="screen",
            parameters=[LaunchConfiguration("params_file"), {"use_sim_time": use_sim_time}],
            remappings=self._remappings(),
        )


def generate_launch_description():
    return RedZoneLaunch(get_package_share_directory(PACKAGE)).description()
