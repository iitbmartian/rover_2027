"""The cameras of the rover: a driver per camera, the tiler and the servo node. Runs on the Jetson.

ros2 launch rover_cameras cameras.launch.py params:=/path/cameras_local.yaml
ros2 launch rover_cameras cameras.launch.py gui:=true   # and the viewer window, needs a screen

The camera list is camera_names of configs/cameras/cameras.yaml, or of the last params file that
gives one. hw_decode:=true or false sets the decoder of every camera and beats the files; empty
leaves it to them. gui:=true also starts camera_viewer, the node of camera_viewer.launch.py; it is
off unless asked, since the Jetson has no screen. The arguments params, late_params, names and
use_sim_time are those of NodeSettings in rover_node_kit.
"""

from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_cameras.view.viewer_launch import ViewerLaunch
from rover_configs import ConfigFiles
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


def decoder_override(value):
    """What hw_decode:=value adds to each driver's parameters."""
    if not value:
        return []
    if value not in ("true", "false"):
        raise RuntimeError(f"hw_decode:={value}: give true or false")
    return [{"hw_decode": value == "true"}]


def start(context):
    decoder = decoder_override(LaunchConfiguration("hw_decode").perform(context))
    gui = ViewerLaunch.wanted(LaunchConfiguration("gui").perform(context))
    settings = NodeSettings.read(context)
    own = str(ConfigFiles().path("cameras/cameras.yaml"))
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
        node("camera_driver", f"camera_driver_{name}", [{"camera_name": name}, *decoder])
        for name in camera_names([own, *settings.params, *settings.late_params])
    ]
    nodes = [*drivers, node("camera_tiler", "camera_tiler"), node("camera_servo", "camera_servo")]
    return [*nodes, ViewerLaunch.node(settings)] if gui else nodes


def generate_launch_description():
    return LaunchDescription(
        [
            # a NumPy 2 installed by pip in ~/.local shadows the system one and breaks `import cv2`
            SetEnvironmentVariable("PYTHONNOUSERSITE", "1"),
            DeclareLaunchArgument(
                "hw_decode",
                default_value="",
                description="true: the Jetson's decoder for every camera; false: software",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="false",
                description="true: also open the viewer window, which needs a screen",
            ),
            *NodeSettings.arguments(),
            OpaqueFunction(function=start),
        ]
    )
