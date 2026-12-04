"""The window from which all localisation tests are chosen and run.

    ros2 launch localisation_testing localisation_testing.launch.py
    ros2 launch localisation_testing localisation_testing.launch.py output_dir:=/tmp/results

The tests run in a ROS domain of their own (test_domain), kept to this machine, because they drive
a rover: nothing of them reaches a real one on the network.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def window(context):
    arguments = ["--domain", LaunchConfiguration("test_domain").perform(context)]
    out = LaunchConfiguration("output_dir").perform(context)
    if out:
        arguments += ["--out", out]
    return [
        Node(
            package="localisation_testing",
            executable="localisation_gui.py",
            arguments=arguments,
            output="screen",
            # a cancelled run takes a while to stop its simulator, which must not be cut short
            sigterm_timeout="120",
            sigkill_timeout="30",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output_dir",
                default_value="",
                description="results folder, a new one in ~/localisation_results when empty",
            ),
            DeclareLaunchArgument(
                "test_domain", default_value="73", description="ROS_DOMAIN_ID of the test runs"
            ),
            OpaqueFunction(function=window),
        ]
    )
