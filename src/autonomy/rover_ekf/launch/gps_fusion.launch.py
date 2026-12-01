"""navsat_transform_node: turn a NavSatFix into odometry/gps, which the filter can fuse.

    gps_topic (NavSatFix)  \\
    imu_topic (Imu)         > navsat_transform_node -> odometry/gps
    odometry/filtered      /

Included by ekf.launch.py with use_gps:=true. The simulator publishes no NavSatFix, so this path
needs a GPS source and has not been tested with one.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("rover_ekf"), "config", "navsat_transform.yaml"
    )
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gps_topic", default_value="/gps/fix", description="sensor_msgs/NavSatFix topic"
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="imu_relay",
                description="sensor_msgs/Imu topic giving the heading",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="take time from /clock, true in a simulator",
            ),
            Node(
                package="robot_localization",
                executable="navsat_transform_node",
                name="navsat_transform_node",
                output="screen",
                parameters=[config, {"use_sim_time": sim_time}],
                remappings=[
                    ("imu", LaunchConfiguration("imu_topic")),
                    ("gps/fix", LaunchConfiguration("gps_topic")),
                ],
            ),
        ]
    )
