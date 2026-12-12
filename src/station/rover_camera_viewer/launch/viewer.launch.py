"""The camera window of the base station.

ros2 launch rover_camera_viewer viewer.launch.py

The arguments params, late_params, names and use_sim_time are those of NodeSettings in
rover_node_kit.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node
from rover_node_kit.launch.node_settings import NodeSettings


def start(context):
    settings = NodeSettings.read(context)
    own = Path(get_package_share_directory("rover_camera_viewer")) / "config" / "viewer.yaml"
    return [
        Node(
            package="rover_camera_viewer",
            executable="camera_viewer",
            name="camera_viewer",
            parameters=settings.parameters([str(own)]),
            remappings=list(settings.renames),
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            # a NumPy 2 installed by pip in ~/.local shadows the system one and breaks `import cv2`
            SetEnvironmentVariable("PYTHONNOUSERSITE", "1"),
            *NodeSettings.arguments(),
            OpaqueFunction(function=start),
        ]
    )
