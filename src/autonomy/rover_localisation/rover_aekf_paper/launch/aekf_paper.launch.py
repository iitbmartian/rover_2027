"""The adaptive EKF and the GPS conversion, on top of the shared wheel chain.

The settings are config/localization.yaml, an argument given here wins over the file. The wheel
chain is started from rover_localization_base with its own settings, noisy_wheels is passed on.

ros2 launch rover_aekf_paper aekf_paper.launch.py use_imu:=true use_sim_time:=true  # simulator
"""

from launch_ros.actions import Node
from rover_aekf_paper.settings import load, node_parameters
from rover_localization_base.rl_launch import filter_launch_description


def make_node(settings, on, odom_topic, suffix=""):
    return Node(
        package="rover_aekf_paper",
        executable="aekf_paper",
        name="aekf_paper_node" + suffix,
        output="screen",
        parameters=[node_parameters(settings, on)],
        remappings=[("odometry/filtered", odom_topic)] if odom_topic else [],
    )


def generate_launch_description():
    return filter_launch_description("rover_aekf_paper", make_node, load)
