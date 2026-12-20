"""The window of the camera viewer alone: the picture of the cameras, clicks and arrow keys.
Runs on the base station or any machine that reaches the rover's cameras/ topics.

ros2 launch rover_cameras camera_viewer.launch.py

It is the node that cameras.launch.py starts with gui:=true. The arguments params, late_params,
names and use_sim_time are those of NodeSettings in rover_node_kit.
"""

from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from rover_cameras.view.viewer_launch import ViewerLaunch
from rover_node_kit.launch.node_settings import NodeSettings


def start(context):
    return [ViewerLaunch.node(NodeSettings.read(context))]


def generate_launch_description():
    return LaunchDescription(
        [
            # a NumPy 2 installed by pip in ~/.local shadows the system one and breaks `import cv2`
            SetEnvironmentVariable("PYTHONNOUSERSITE", "1"),
            *NodeSettings.arguments(),
            OpaqueFunction(function=start),
        ]
    )
