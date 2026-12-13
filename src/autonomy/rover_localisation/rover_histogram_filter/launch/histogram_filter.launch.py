"""The histogram filter and the GPS conversion, on top of the shared wheel chain.

The settings are config/localization.yaml, an argument given here wins over the file. The wheel
chain is started from rover_localization_base with its own settings, noisy_wheels is passed on.

ros2 launch rover_histogram_filter histogram_filter.launch.py use_imu:=true use_sim_time:=true
"""

from launch_ros.actions import Node
from rover_histogram_filter.settings import load, node_parameters
from rover_localization_base.rl_launch import filter_launch_description


def make_node(settings, on, odom_topic, suffix=""):
    return Node(
        package="rover_histogram_filter",
        executable="histogram_filter",
        name="histogram_filter_node" + suffix,
        output="screen",
        parameters=[node_parameters(settings, on)],
        remappings=[("odometry/filtered", odom_topic)] if odom_topic else [],
    )


def generate_launch_description():
    return filter_launch_description("rover_histogram_filter", make_node, load)
