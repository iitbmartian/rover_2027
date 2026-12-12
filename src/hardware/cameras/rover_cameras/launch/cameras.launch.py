"""The cameras of the rover: a driver per camera, the tiler and the servo node. Runs on the Jetson.

ros2 launch rover_cameras cameras.launch.py params:=/path/cameras_local.yaml

The camera list is camera_names of config/cameras.yaml, or of the last params file that gives one.
The arguments params, late_params, names and use_sim_time are those of NodeSettings in
rover_node_kit.
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node
from rover_node_kit.launch.node_settings import NodeSettings


def camera_names(files):
    """camera_names of the /** block, the last file that has one wins."""
    names = []
    for path in files:
        block = (yaml.safe_load(Path(path).read_text()) or {}).get("/**") or {}
        names = block.get("ros__parameters", {}).get("camera_names", names)
    if not names:
        raise RuntimeError(f"no camera_names in {', '.join(map(str, files))}")
    return names


def start(context):
    settings = NodeSettings.read(context)
    own = str(Path(get_package_share_directory("rover_cameras")) / "config" / "cameras.yaml")
    parameters = settings.parameters([own])

    def node(executable, name, extra=()):
        return Node(
            package="rover_cameras",
            executable=executable,
            name=name,
            parameters=[*parameters, *extra],
            remappings=list(settings.renames),
            output="screen",
            respawn=True,
            respawn_delay=2.0,
        )

    drivers = [
        node("camera_driver", f"camera_driver_{name}", [{"camera_name": name}])
        for name in camera_names([own, *settings.params, *settings.late_params])
    ]
    return [*drivers, node("camera_tiler", "camera_tiler"), node("camera_servo", "camera_servo")]


def generate_launch_description():
    return LaunchDescription(
        [
            # a NumPy 2 installed by pip in ~/.local shadows the system one and breaks `import cv2`
            SetEnvironmentVariable("PYTHONNOUSERSITE", "1"),
            *NodeSettings.arguments(),
            OpaqueFunction(function=start),
        ]
    )
