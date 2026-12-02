"""navsat_transform_node: turn a NavSatFix into odometry/gps, which the filter can fuse.

    gps_topic (NavSatFix)  \\
    imu_topic (Imu)         > navsat_transform_node -> odometry/gps
    odometry/filtered      /

Included by ekf.launch.py with use_gps:=true. The settings are the `navsat` section of
config/localization.yaml. The simulator publishes no NavSatFix, so this path needs a GPS source and
has not been tested with one.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_ekf.settings import gps_topic, load_settings, navsat_parameters, switches


def navsat(context):
    path = LaunchConfiguration("config_file").perform(context) or os.path.join(
        get_package_share_directory("rover_ekf"), "config", "localization.yaml"
    )
    settings = load_settings(path)
    on = switches(settings, {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context)})
    params, file_imu_topic = navsat_parameters(settings, on)
    imu_topic = LaunchConfiguration("imu_topic").perform(context) or file_imu_topic
    topic = gps_topic(settings, LaunchConfiguration("gps_topic").perform(context))
    return [
        Node(
            package="robot_localization",
            executable="navsat_transform_node",
            name="navsat_transform_node",
            output="screen",
            parameters=[params],
            remappings=[("imu", imu_topic), ("gps/fix", topic)],
        )
    ]


def generate_launch_description():
    empty = "an empty value means the value in the settings file"
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value="", description="settings file"),
            DeclareLaunchArgument("gps_topic", default_value="", description=empty),
            DeclareLaunchArgument("imu_topic", default_value="", description=empty),
            DeclareLaunchArgument("use_sim_time", default_value="", description=empty),
            OpaqueFunction(function=navsat),
        ]
    )
