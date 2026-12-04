"""navsat_transform_node: turn a NavSatFix into odometry/gps, which the filter can fuse.

    gps_topic (NavSatFix) -> gps_relay  \\
    imu_topic (Imu)                      > navsat_transform_node -> odometry/gps
    odometry/filtered                   /

Included by the launch file of a filter with use_gps:=true. The settings are the `navsat` section of
the filter's settings file, given as config_file, and the `gps_relay` section of
config/wheel_odometry.yaml, which gives a covariance to a fix without one. The simulator has a GPS
on /gps/fix. Not tried with a real receiver.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rover_localization_base.rl_settings import (
    FILTER_SWITCHES,
    gps_topic,
    load_settings,
    navsat_parameters,
    switches,
)
from rover_localization_base.wheel_settings import gps_relay_parameters, load_wheel_settings


def navsat(context):
    path = LaunchConfiguration("config_file").perform(context)
    if not path:
        raise ValueError("config_file is needed: the settings file of the filter")
    settings = load_settings(path, ("switches", "navsat"), FILTER_SWITCHES)
    given = {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context)}
    on = switches(settings, FILTER_SWITCHES, given)
    params, file_imu_topic = navsat_parameters(settings, on)
    imu_topic = LaunchConfiguration("imu_topic").perform(context) or file_imu_topic
    topic = gps_topic(settings, LaunchConfiguration("gps_topic").perform(context))
    odom_topic = LaunchConfiguration("odom_topic").perform(context) or "odometry/filtered"
    wheel_file = os.path.join(
        get_package_share_directory("rover_localization_base"), "config", "wheel_odometry.yaml"
    )
    return [
        Node(
            package="rover_localization_base",
            executable="gps_relay",
            name="gps_relay",
            output="screen",
            parameters=[gps_relay_parameters(load_wheel_settings(wheel_file))],
            remappings=[("gps/fix", topic)],
        ),
        Node(
            package="robot_localization",
            executable="navsat_transform_node",
            name="navsat_transform_node",
            output="screen",
            parameters=[params],
            remappings=[
                ("imu", imu_topic),
                ("gps/fix", "gps_relay"),
                ("odometry/filtered", odom_topic),
            ],
        ),
    ]


def generate_launch_description():
    empty = "an empty value means the value in the settings file"
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file", default_value="", description="settings file of the filter"
            ),
            DeclareLaunchArgument("gps_topic", default_value="", description=empty),
            DeclareLaunchArgument("imu_topic", default_value="", description=empty),
            DeclareLaunchArgument("use_sim_time", default_value="", description=empty),
            DeclareLaunchArgument("odom_topic", default_value="", description="estimate topic"),
            OpaqueFunction(function=navsat),
        ]
    )
